// SPDX-License-Identifier: GPL-2.0+
/*
 * stage2_loader — NEORV32 multi-payload xmodem loader
 *
 * Supports two modes:
 *   Mode 'u': Load U-Boot to SDRAM, CRC verify, jump (original behavior)
 *   Mode 'l': Load Linux kernel + DTB + initramfs, jump to kernel
 *
 * Host sends mode byte ('u' or 'l') after stage2 prints its ready prompt.
 * If no mode byte within 3s, defaults to 'u' (backward compatible).
 */

#include <neorv32.h>
#include <stdint.h>
#include "sd.h"
#include "sha256_hw.h"
#include "rot_golden.h"   /* baked-in expected hashes (Option A CRTM) */
#include "lutcodec.h"     /* Phase 7: LUT mask editor */
#include "crc16.h"        /* Phase 7: RBF frame CRC */
#include "crc32_iso.h"    /* Phase 8: edits.bin integrity CRC + xmodem CRC */
#include "epcs.h"         /* Phase 3: EPCS16 driver via wb_altasmi_parallel */
#include "remote_update.h" /* Phase 4: EPCS remote-update via wb_altremote_update */

#define UBOOT_LOAD_ADDR   0x40000000UL
#define KERNEL_LOAD_ADDR  0x40000000UL
#define DTB_LOAD_ADDR     0x41F00000UL
#define INITRD_LOAD_ADDR  0x41F80000UL
/* mode_t / mode_g scratch for the BASE .rbf — well past kernel end
 * (~1.5 MB) and far below DTB (0x41F00000). 720 sectors max. */
#define TPU_SCRATCH_ADDR  0x41000000UL
/* mode_g scratch for edits.bin — 1 MB before DTB, 32 KB max
 * (EDITS_MAX_SEC = 64 sectors per sd_layout.py v4). */
#define EDITS_SCRATCH_ADDR 0x41E00000UL
/* mode_t / mode_g EPCS read-back scratch — 4 MB above TPU_SCRATCH_ADDR,
 * 10 MB below EDITS_SCRATCH_ADDR.  Fits the same ~368 KB image used as
 * the source, lets us SHA the EPCS contents without clobbering source. */
#define EPCS_READBACK_ADDR 0x41400000UL

/* Plan C-1 v5 mode H: EP4CE10F17C8 .rbf byte length.  Page 0 and slot 1
 * are both compiled to exactly this size by Quartus 21.1 Lite under the
 * project's pinned QSF.  Used by mode_fabric_surgery to bound the SDRAM
 * scratch buffer + epcs_fast_read length. */
#define MODE_H_RBF_BYTES   368011u
#define UART_BAUD         115200

/* Plan C-1 v2: on-chip TPU peripheral at XBUS 0xF0000000.
 *   0xF0000000-0xF000003F  systolic-array regs
 *   0xF0000040-0xF000043F  LUT memory (256 × 32-bit, M9K-backed)
 * Used by mode_g (C-1 reinterpretation) for SD→on-chip dynamic load. */
#define TPU_BASE          0xF0000000UL
#define TPU_LUT_BASE      (TPU_BASE + 0x40UL)
#define TPU_LUT_MAX       256u

#define SOH   0x01
#define EOT   0x04
#define ACK   0x06
#define NAK   0x15
#define CAN   0x18

#define XMODEM_BLOCK_SIZE  128
#define XMODEM_TIMEOUT_MS  3000
#define XMODEM_RETRY_MAX   20

static void uart_putc(char c)  { neorv32_uart0_putc(c); }
static void uart_puts(const char *s) { while (*s) uart_putc(*s++); }

/* Non-static trampolines so sd.c can reuse without bloating its own strings. */
void uart_putc_ext(char c)       { uart_putc(c); }
void uart_puts_ext(const char *s){ uart_puts(s); }
void uart_puthex32_ext(uint32_t v);

static void uart_puthex32(uint32_t v)
{
    const char hex[] = "0123456789abcdef";
    uart_puts("0x");
    for (int i = 28; i >= 0; i -= 4)
        uart_putc(hex[(v >> i) & 0xF]);
}

void uart_puthex32_ext(uint32_t v) { uart_puthex32(v); }

/* Diagnostic trap handler — prints mcause/mepc/mtval via UART.
 * Lives in IMEM, set as mtvec before jumping to kernel.
 * If the kernel traps before setting its own mtvec, we catch it. */
extern void _diag_trap_handler(void);

__asm__ (
    ".section .text\n"
    ".align 4\n"
    ".global _diag_trap_handler\n"
    "_diag_trap_handler:\n"
    /* Use DMEM top as emergency stack */
    "  li sp, 0x80002000\n"
    "  j diag_trap_handler_c\n"
);

void __attribute__((noreturn)) diag_trap_handler_c(void)
{
    uint32_t mcause, mepc, mtval;
    __asm__ volatile ("csrr %0, mcause" : "=r"(mcause));
    __asm__ volatile ("csrr %0, mepc"   : "=r"(mepc));
    __asm__ volatile ("csrr %0, mtval"  : "=r"(mtval));

    uart_puts("\r\n!TRAP mcause=");
    uart_puthex32(mcause);
    uart_puts(" mepc=");
    uart_puthex32(mepc);
    uart_puts(" mtval=");
    uart_puthex32(mtval);
    uart_puts("\r\n");
    while (1) {}
}

static int uart_getc_timeout(uint32_t timeout_ms)
{
    uint32_t cycles_per_ms = neorv32_sysinfo_get_clk() / 1000;
    uint64_t deadline = neorv32_cpu_get_cycle()
                      + (uint64_t)timeout_ms * cycles_per_ms;
    while (neorv32_cpu_get_cycle() < deadline) {
        if (neorv32_uart0_char_received())
            return (int)(uint8_t)neorv32_uart0_char_received_get();
    }
    return -1;
}

/* Simple SDRAM test: write pattern, read back (use high SDRAM to avoid kernel area) */
static int sdram_test(void)
{
    volatile uint32_t *base = (volatile uint32_t *)0x41F00000UL;
    uint32_t n = 64;

    uart_puts("[stage2] SDRAM word-write test...\r\n");
    for (uint32_t i = 0; i < n; i++)
        base[i] = 0xDEAD0000 | i;

    uint32_t errors = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t got = base[i];
        uint32_t exp = 0xDEAD0000 | i;
        if (got != exp) {
            uart_puts("  FAIL["); uart_puthex32(i);
            uart_puts("]: exp="); uart_puthex32(exp);
            uart_puts(" got="); uart_puthex32(got);
            uart_puts("\r\n");
            errors++;
            if (errors > 4) break;
        }
    }
    if (errors == 0) {
        uart_puts("[stage2] SDRAM test PASS\r\n");
        return 1;
    }
    return 0;
}

/* Pre-flight SDRAM check on TPU_SCRATCH_ADDR (the 368 KB region the
 * mode_t / mode_g paths fill from SD before EPCS write).  sdram_test()
 * above only covers 0x41F00000 — a single gross failure in the scratch
 * region would otherwise corrupt the SHA-verified TPU image silently. */
static int sdram_test_scratch(void)
{
    volatile uint32_t *base = (volatile uint32_t *)TPU_SCRATCH_ADDR;
    const uint32_t n = 32;

    uart_puts("[stage2] SDRAM scratch test @");
    uart_puthex32(TPU_SCRATCH_ADDR);
    uart_puts("...");

    for (uint32_t i = 0; i < n; i++)
        base[i] = 0xCAFE0000u ^ (i * 0x01010101u);

    for (uint32_t i = 0; i < n; i++) {
        uint32_t got = base[i];
        uint32_t exp = 0xCAFE0000u ^ (i * 0x01010101u);
        if (got != exp) {
            uart_puts(" FAIL[");  uart_puthex32(i);
            uart_puts("] exp=");  uart_puthex32(exp);
            uart_puts(" got=");   uart_puthex32(got);
            uart_puts("\r\n");
            return 0;
        }
    }
    uart_puts(" PASS\r\n");
    return 1;
}

static uint32_t xmodem_receive(uint8_t *dest)
{
    uint8_t blk_num = 1;
    uint32_t total  = 0;
    int retries     = 0;

    uart_putc(NAK);

    while (1) {
        int c = uart_getc_timeout(XMODEM_TIMEOUT_MS);

        if (c < 0) {
            retries++;
            if (retries > XMODEM_RETRY_MAX) {
                uart_putc(CAN); uart_putc(CAN);
                uart_puts("\r\n[!] xmodem timeout\r\n");
                return 0;
            }
            uart_puts("\r\n[stage2] waiting for sender (NAK)...\r\n");
            uart_putc(NAK);
            continue;
        }

        if (c == EOT) { uart_putc(ACK); return total; }
        if (c == CAN) { uart_puts("\r\n[!] xmodem cancelled\r\n"); return 0; }
        if (c != SOH) continue;

        int bn  = uart_getc_timeout(1000);
        int bnc = uart_getc_timeout(1000);
        if (bn < 0 || bnc < 0) { uart_putc(NAK); continue; }

        uint8_t buf[XMODEM_BLOCK_SIZE];
        uint8_t csum = 0;
        int ok = 1;
        for (int i = 0; i < XMODEM_BLOCK_SIZE; i++) {
            int b = uart_getc_timeout(1000);
            if (b < 0) { ok = 0; break; }
            buf[i] = (uint8_t)b;
            csum  += (uint8_t)b;
        }
        if (!ok) { uart_putc(NAK); continue; }

        int recv_csum = uart_getc_timeout(1000);
        if (recv_csum < 0) { uart_putc(NAK); continue; }

        if ((uint8_t)bn != blk_num || (uint8_t)bnc != (uint8_t)(~blk_num) ||
            (uint8_t)recv_csum != csum) {
            retries++;
            uart_putc(NAK);
            continue;
        }

        retries = 0;
        for (int i = 0; i < XMODEM_BLOCK_SIZE; i++)
            dest[total + i] = buf[i];
        total += XMODEM_BLOCK_SIZE;
        blk_num++;
        uart_putc(ACK);
    }
}

/* Receive via xmodem with CRC-32 verification */
static uint32_t xmodem_receive_verified(uint8_t *dest, const char *name)
{
    uart_puts("[stage2] send "); uart_puts(name);
    uart_puts(" via xmodem\r\n");

    uint32_t size = xmodem_receive(dest);
    if (size == 0) {
        uart_puts("[!] "); uart_puts(name); uart_puts(" xmodem FAILED\r\n");
        return 0;
    }

    uint32_t crc = crc32(dest, size);
    uart_puts("[stage2] "); uart_puts(name);
    uart_puts(" size="); uart_puthex32(size);
    uart_puts(" CRC:"); uart_puthex32(crc);
    uart_puts("\r\n");

    int resp = uart_getc_timeout(5000);
    if (resp == NAK) {
        uart_puts("[!] CRC mismatch for "); uart_puts(name);
        uart_puts(" — halting\r\n");
        return 0;
    }
    /* ACK or no response: proceed */
    return size;
}

/* Dump first N words for visual verification */
static void dump_words(uint32_t addr, int n)
{
    volatile uint32_t *p = (volatile uint32_t *)addr;
    for (int i = 0; i < n; i++) {
        if (i % 4 == 0) {
            uart_puts("\r\n  ");
            uart_puthex32(addr + i * 4);
            uart_puts(": ");
        }
        uart_puthex32(p[i]);
        uart_putc(' ');
    }
    uart_puts("\r\n");
}

/* Mode 'P': Phase 3 EPCS driver probe.
 *
 * Reads 64 B from EPCS offset 0x000000 and hex-dumps over UART (4 rows
 * × ~22 chars = ~90 ms at 115200 8N1, comfortably under the rublock WD
 * timeout window observed in Phase 4.1).  Then reads + prints the flash
 * status register.  End-to-end check that the wb_altasmi_parallel
 * handshake (read level + shift_bytes pulses + DV + dataout) and the
 * RDSR path both work on silicon.
 *
 * Expected for an EPCS programmed with the AX301 factory ALINX image:
 * the first 4 bytes are the .pof header (commonly 0x6A 0xA5 / similar
 * boot tag depending on toolchain) followed by Cyclone IV configuration
 * bitstream data.  Empty EPCS reads as all 0xFF.  Status register on a
 * quiescent flash reads 0x00 (or 0x02 if WEL still set from a prior
 * WREN, but our driver doesn't leave WEL hanging).
 *
 * Once Phase 4 is back and the WD is no longer a race, extend the read
 * length to a full sector or two for offline-comparable dumps.
 */
#define EPCS_PROBE_BYTES   64u

/* Diagnostic mode 'P' (post-NH1-refutation): inline STATUS-trace probe.
 *
 * Bypasses epcs.c entirely.  Goal: in ONE HW test, capture enough of the
 * altasmi state machine's reaction to each CTRL write that we can
 * discriminate NH2/NH3/NH4/NH5 (see reference-rublock-complexity.md
 * §"after retraction + NH1 HW test").
 *
 * Phase A — RDSR path (no shift_bytes).  If this works the megafunction
 * ↔ AS-pin layer is healthy and the hang is shift_bytes- or read-opcode-
 * specific.  If RDSR busy stays high or DV never asserts after RDSR,
 * the failure is at the megafunction-to-flash interface (NH2/NH3/NH5).
 *
 * Phase B — single-byte READ at addr 0.  STATUS sampled after every
 * CTRL write.  Both wait_not_busy and wait_data_valid replaced with
 * bounded iter loops; STATUS printed periodically during the wait.
 *
 * Classification (interpret the trace post-hoc):
 *   - Phase-A RDSR busy never falls          → NH2/NH3 (arb/pin-mux layer)
 *   - illegal_erase or illegal_write sticky  → NH5 (opcode rejected — chip mismatch)
 *   - Phase-A OK, Phase-B busy stuck high    → NH2/NH3 on READ path
 *   - Phase-A OK, busy normal, DV never      → NH4 (shift_bytes pulse) or NH3
 *   - Phase-B succeeds (DV asserts, byte 0)  → diagnostic itself is wrong;
 *                                              re-examine epcs.c vs this code
 */
static void mode_epcs_probe(void)
{
    #define DP_BASE    0xF2000000UL
    #define DP_CTRL    ((volatile uint32_t *)(DP_BASE + 0x00))
    #define DP_ADDR    ((volatile uint32_t *)(DP_BASE + 0x04))
    #define DP_STATUS  ((volatile uint32_t *)(DP_BASE + 0x0C))
    #define DP_DATAOUT ((volatile uint32_t *)(DP_BASE + 0x10))
    #define DP_ESTAT   ((volatile uint32_t *)(DP_BASE + 0x14))
    /* NH14: read_address output of the megafunction (NH7 wired to MMIO).
     * Probe to distinguish (a) megafunction loads addr per-op vs (b)
     * read_add_cntr accumulates across ops vs (c) addr never loads at all. */
    #define DP_RADDR   ((volatile uint32_t *)(DP_BASE + 0x18))

    /* CTRL bits (from epcs.c + NH8 v3 wrapper) */
    #define DC_READ        (1u << 0)
    #define DC_RD_STATUS   (1u << 3)
    #define DC_SHIFT_BYTES (1u << 4)
    #define DC_RESET       (1u << 6)   /* NH13: 1-cycle pulse; wrapper NH13
                                          stretches to 16 cycles for the
                                          megafunction ≥250 ns reset spec */
    #define DC_RDEN_DROP   (1u << 7)   /* NH8 v3: drops rden for 1 cycle */
    #define DC_FAST_READ   (1u << 8)   /* NH9: opcode 0x0B + 24-bit addr + 1 dummy byte */

    /* STATUS bits (from epcs.c — wrapper concat {ill_w, ill_e, dv, busy}) */
    /* STATUS_BUSY=b0, STATUS_DV=b1, STATUS_ILL_ERASE=b2, STATUS_ILL_WRITE=b3 */

    uart_puts("[P] diagnostic STATUS-trace probe v1\r\n");

    /* ---- Step P0: STATUS at idle (no CTRL writes yet) ---- */
    uart_puts("[P] s0 idle STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts(" RADDR=");
    uart_puthex32(*DP_RADDR);
    uart_puts("\r\n");

    /* =================================================================
     * Phase A — RDSR (no shift_bytes, simplest opcode path)
     * ================================================================= */
    uart_puts("[P] --- Phase A: RDSR ---\r\n");

    *DP_CTRL = DC_RD_STATUS;
    uart_puts("[P] A1 after CTRL=RD_STATUS STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    {
        /* NH9 PROBE v2 — bounded wait_not_busy with PERIODIC ESTAT sampling.
         * If ESTAT changes across iterations, that confirms the
         * auto-restart hypothesis (megafunction repeatedly completes
         * RDSR while CTRL.b3 held high, updating statreg_int each cycle).
         * Iter cap reduced 10M→1M (~120ms) for faster diag turnaround. */
        uint32_t i;
        uint32_t s = 0;
        uint32_t prints = 0;
        for (i = 0; i < 1000000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
            if ((i & 0x1FFFFu) == 0u && prints < 8u) {
                uint32_t e = *DP_ESTAT;
                uart_puts("[P] A2 wait i=");
                uart_puthex32(i);
                uart_puts(" STATUS=");
                uart_puthex32(s);
                uart_puts(" ESTAT=");
                uart_puthex32(e);
                uart_puts("\r\n");
                prints++;
            }
        }
        uart_puts("[P] A2 done i=");
        uart_puthex32(i);
        uart_puts(" final=");
        uart_puthex32(s);
        uart_puts((i >= 1000000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    uint32_t rdsr_byte = *DP_ESTAT;
    uart_puts("[P] A3 ESTAT=");
    uart_puthex32(rdsr_byte);
    uart_puts("\r\n");

    /* A4 — measure how fast busy drops once CTRL=0 releases the op. */
    *DP_CTRL = 0;
    {
        uint32_t i;
        uint32_t s = 0;
        for (i = 0; i < 10000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
        }
        uart_puts("[P] A4 after CTRL=0 release i=");
        uart_puthex32(i);
        uart_puts(" STATUS=");
        uart_puthex32(s);
        uart_puts((i >= 10000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    /* A5/A6 — workaround test: skip wait_not_busy, use fixed delay.
     * If this returns a valid ESTAT (matching what A3 showed), the
     * "delay-then-read-then-release" pattern is the firmware-side fix. */
    uart_puts("[P] --- A2X: RDSR workaround (delay-then-read) ---\r\n");
    *DP_CTRL = DC_RD_STATUS;
    {
        /* ~256 NOPs ≈ 256 sysclks ≈ 5 µs @ 50 MHz — should be ≥1 RDSR
         * cycle (~150 sysclks per altasmi SPI byte transfer). */
        volatile uint32_t spin;
        for (spin = 0; spin < 256u; spin++) { }
    }
    {
        uint32_t s_mid = *DP_STATUS;
        uint32_t e_mid = *DP_ESTAT;
        uart_puts("[P] A5 after ~256-cycle delay STATUS=");
        uart_puthex32(s_mid);
        uart_puts(" ESTAT=");
        uart_puthex32(e_mid);
        uart_puts("\r\n");
    }
    *DP_CTRL = 0;
    {
        uint32_t i;
        uint32_t s = 0;
        for (i = 0; i < 10000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
        }
        uart_puts("[P] A6 workaround release i=");
        uart_puthex32(i);
        uart_puts(" STATUS=");
        uart_puthex32(s);
        uart_puts((i >= 10000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    /* =================================================================
     * Phase B — READ 1 byte @ 0x000000 (the prior failing path)
     *
     * NH9 NOTE: this phase is now a CONTROL EXPERIMENT.  The wrapper's
     * ctrl_read register was removed when port_fast_read=PORT_USED was
     * added (qmegawiz 21.1 Lite read/fast_read mutex stripped the `read`
     * input port from the megafunction).  CTRL.b0 writes are silently
     * dropped by the wrapper.  Expected trace: B1 STATUS=0x00 immediately,
     * B2 done i=0 final=0x00 OK (no busy ever rises), B4 TIMEOUT with
     * STATUS=0x00 (no DV).  This confirms b0 is dead.  Phase C is the
     * dispositive test.
     * ================================================================= */
    uart_puts("[P] --- Phase B: READ 1B @0 (post-NH9: b0 is no-op) ---\r\n");

    *DP_ADDR = 0x000000u;
    uart_puts("[P] B0 ADDR=0 STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    *DP_CTRL = DC_READ;
    uart_puts("[P] B1 after CTRL=READ STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    {
        uint32_t i;
        uint32_t s = 0;
        uint32_t prints = 0;
        for (i = 0; i < 10000000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
            if ((i & 0xFFFFFu) == 0u && prints < 12u) {
                uart_puts("[P] B2 pre-amble wait i=");
                uart_puthex32(i);
                uart_puts(" STATUS=");
                uart_puthex32(s);
                uart_puts("\r\n");
                prints++;
            }
        }
        uart_puts("[P] B2 done i=");
        uart_puthex32(i);
        uart_puts(" final=");
        uart_puthex32(s);
        uart_puts((i >= 10000000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    *DP_CTRL = DC_READ | DC_SHIFT_BYTES;
    uart_puts("[P] B3 after CTRL=READ|SHIFT_BYTES STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    {
        /* bounded wait_data_valid.  Same iter scale as wait_not_busy. */
        uint32_t i;
        uint32_t s = 0;
        uint32_t prints = 0;
        for (i = 0; i < 10000000u; i++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
            if ((i & 0xFFFFFu) == 0u && prints < 12u) {
                uart_puts("[P] B4 dv_wait i=");
                uart_puthex32(i);
                uart_puts(" STATUS=");
                uart_puthex32(s);
                uart_puts("\r\n");
                prints++;
            }
        }
        uart_puts("[P] B4 done i=");
        uart_puthex32(i);
        uart_puts(" final=");
        uart_puthex32(s);
        uart_puts((i >= 10000000u) ? " TIMEOUT\r\n" : " OK\r\n");

        if (s & 0x2u) {
            uint32_t b = *DP_DATAOUT;
            uart_puts("[P] B5 DATAOUT=");
            uart_puthex32(b);
            uart_puts("\r\n");
        }
    }

    /* NH8 v3: pulse rden_drop to terminate the read.  This is the last
     * byte (we asked for 1), so drop rden for one cycle to fire
     * end_read_reg → busy_wire deasserts → operation completes. */
    *DP_CTRL = DC_READ | DC_RDEN_DROP;
    uart_puts("[P] B5b after CTRL=READ|RDEN_DROP STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    /* Bounded wait for busy=0 after rden drop. */
    {
        uint32_t i;
        uint32_t s = 0;
        for (i = 0; i < 10000000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
        }
        uart_puts("[P] B5c post_rden_drop_wait i=");
        uart_puthex32(i);
        uart_puts(" final=");
        uart_puthex32(s);
        uart_puts((i >= 10000000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    *DP_CTRL = 0;
    uart_puts("[P] B6 after CTRL=0 STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    /* =================================================================
     * Phase C — FAST_READ 4B @0x000000 (NH9: port_fast_read=PORT_USED)
     *
     * port_fast_read regen exposes do_fast_read as a real input; this
     * brings end_read_reg's data_in (via the (do_read | do_fast_read)
     * OR-term in epcs_ctrl.v line 826) back from the pruning that
     * patch 0012 only partially addressed.  Critically, FAST_READ also
     * enables the stage3 do_wait_dummyclk FSM-unlock at epcs_ctrl.v
     * line 383 — the only fast_read-specific escape from the pre-amble
     * gates that READ lacks.  If Phase B hung in stage3 (busy_wire stuck
     * = do_read=1 stuck = FSM frozen with end_add_cycle never firing),
     * Phase C should clear it via that unlock.
     *
     * NB: NO wait_not_busy after CTRL=FAST_READ.  busy_wire = do_fast_read
     * for the whole op, so wait_not_busy would always TIMEOUT here.  We
     * go straight from CTRL=FAST_READ to the SHIFT_BYTES + wait_dv loop;
     * the pre-amble + first byte completes inside the wait_dv window.
     * ================================================================= */
    uart_puts("[P] --- Phase C: FAST_READ 4B @0 ---\r\n");

    /* NH13: pulse DC_RESET before each FAST_READ so the megafunction's
     * internal read_add_cntr starts from addr (instead of accumulating
     * across operations).  Wrapper stretches this to 16 sysclk cycles
     * (320 ns) to clear the megafunction's 250 ns reset spec.  Sw delay
     * ensures stretcher deasserts before the next CTRL=FAST_READ. */
    *DP_CTRL = DC_RESET;
    for (volatile int i = 0; i < 32; i++) { /* stretcher delay */ }

    /* NH14: RADDR before ADDR write — is megafunction's counter cleared? */
    uart_puts("[P] C-pre-addr RADDR=");
    uart_puthex32(*DP_RADDR);
    uart_puts("\r\n");

    *DP_ADDR = 0x000000u;
    uart_puts("[P] C0 ADDR=0 STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts(" RADDR=");
    uart_puthex32(*DP_RADDR);
    uart_puts("\r\n");

    *DP_CTRL = DC_FAST_READ;
    uart_puts("[P] C1 after CTRL=FAST_READ STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    /* Read 4 bytes — enough to see the ALINX header pattern.  Each iter:
     * pulse SHIFT_BYTES, bounded-wait DV, read DATAOUT. */
    for (uint32_t byte_i = 0; byte_i < 4u; byte_i++) {
        *DP_CTRL = DC_FAST_READ | DC_SHIFT_BYTES;

        uint32_t i;
        uint32_t s = 0;
        for (i = 0; i < 10000000u; i++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }

        uart_puts("[P] C2 byte=");
        uart_puthex32(byte_i);
        uart_puts(" wait_dv i=");
        uart_puthex32(i);
        uart_puts(" STATUS=");
        uart_puthex32(s);

        if (s & 0x2u) {
            uint32_t b = *DP_DATAOUT;
            uart_puts(" DATAOUT=");
            uart_puthex32(b);
            uart_puts("\r\n");
        } else {
            uart_puts(" TIMEOUT\r\n");
            break;
        }
    }

    /* Terminate: pulse RDEN_DROP while holding FAST_READ.  end_read_reg
     * fires (~rden & do_fast_read & data_valid & end_read_byte) →
     * FSM exits stage4 → busy_wire deasserts. */
    *DP_CTRL = DC_FAST_READ | DC_RDEN_DROP;
    uart_puts("[P] C3 after CTRL=FAST_READ|RDEN_DROP STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts("\r\n");

    {
        uint32_t i;
        uint32_t s = 0;
        for (i = 0; i < 10000000u; i++) {
            s = *DP_STATUS;
            if (!(s & 0x1u)) break;
        }
        uart_puts("[P] C4 post_rden_drop_wait i=");
        uart_puthex32(i);
        uart_puts(" final=");
        uart_puthex32(s);
        uart_puts((i >= 10000000u) ? " TIMEOUT\r\n" : " OK\r\n");
    }

    *DP_CTRL = 0;
    uart_puts("[P] C5 after CTRL=0 STATUS=");
    uart_puthex32(*DP_STATUS);
    uart_puts(" RADDR=");
    uart_puthex32(*DP_RADDR);
    uart_puts("\r\n");

    /* Wait for NH10 auto-terminate to fully release busy before any
     * follow-on FAST_READ in Phase D.  fast_read_reg can't latch the
     * next op until busy drops. */
    {
        uint32_t i;
        for (i = 0; i < 10000u; i++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
        uart_puts("[P] C6 release_wait i=");
        uart_puthex32(i);
        uart_puts(" STATUS=");
        uart_puthex32(*DP_STATUS);
        uart_puts("\r\n");
    }

    /* =================================================================
     * Phase D — Cross-address sanity for Phase C byte interpretation
     *
     * Reads 4 bytes at three addresses to disambiguate the "Phase C
     * addr-0 bytes differ between bitstreams" finding (NH9 5145a6d7
     * = 0x7d 0x21 0x0f 0x00; NH10 43f8578e = 0x21 0x00 0x88 0x00).
     * Hypotheses:
     *   - off-by-one in dummy-byte handling → would show in D1 vs D2
     *   - alignment correct, addr-0 content really is what we see →
     *     D0 (blank-flash @ 0x100000) returns 0xff = alignment OK
     *   - cold-boot transient → D2 (addr=0 second time, same boot)
     *     should MATCH Phase C bytes if intra-boot deterministic
     *
     * Three sub-reads, each: ADDR set → CTRL=FAST_READ → shift 4 bytes
     * → CTRL=0 → wait busy=0.  No RDEN_DROP pulse; rely on NH10
     * auto-terminate.
     * ================================================================= */
    uart_puts("[P] --- Phase D: cross-address sanity ---\r\n");

    static const uint32_t D_ADDRS[3] = {
        0x100000u,  /* D0 — well past 368011 B ALINX bitstream; expect 0xff */
        0x000000u,  /* D1 — same as Phase C; intra-boot determinism check */
        0x000010u,  /* D2 — small offset; sanity that addr arithmetic works */
    };
    for (uint32_t r = 0; r < 3u; r++) {
        uint32_t a = D_ADDRS[r];

        /* NH13: pulse DC_RESET between iterations (and on the first
         * iteration) — see Phase C comment for rationale. */
        *DP_CTRL = DC_RESET;
        for (volatile int i = 0; i < 32; i++) { /* stretcher delay */ }

        /* NH14: RADDR before+after each ADDR write per D-iter. */
        uart_puts("[P] D");
        uart_puthex32(r);
        uart_puts(" pre-addr RADDR=");
        uart_puthex32(*DP_RADDR);
        uart_puts("\r\n");

        *DP_ADDR = a;

        uart_puts("[P] D");
        uart_puthex32(r);
        uart_puts(" post-addr RADDR=");
        uart_puthex32(*DP_RADDR);
        uart_puts("\r\n");

        *DP_CTRL = DC_FAST_READ;

        for (uint32_t byte_i = 0; byte_i < 4u; byte_i++) {
            *DP_CTRL = DC_FAST_READ | DC_SHIFT_BYTES;

            uint32_t i;
            uint32_t s = 0;
            for (i = 0; i < 1000000u; i++) {
                s = *DP_STATUS;
                if (s & 0x2u) break;
            }

            uart_puts("[P] D");
            uart_puthex32(r);
            uart_puts(" addr=");
            uart_puthex32(a);
            uart_puts(" byte=");
            uart_puthex32(byte_i);
            uart_puts(" i=");
            uart_puthex32(i);

            if (s & 0x2u) {
                uint32_t b = *DP_DATAOUT;
                uart_puts(" DATAOUT=");
                uart_puthex32(b);
                uart_puts("\r\n");
            } else {
                uart_puts(" TIMEOUT\r\n");
                break;
            }
        }

        /* NH10 auto-terminate: just clear CTRL, busy will drop. */
        *DP_CTRL = 0;
        {
            uint32_t i;
            for (i = 0; i < 10000u; i++) {
                if (!(*DP_STATUS & 0x1u)) break;
            }
            /* No print per release wait — keep trace compact. */
            (void)i;
        }
    }

    /* =================================================================
     * Phase E — NH15 one-byte-per-op (latch-lock falsification)
     *
     * Hypothesis (NH15): the Phase C/D non-deterministic bytes are caused
     * by the wrapper's latched_dataout being overwritten by every
     * am_data_valid pulse during a FAST_READ's continuous stream.  Wrapper
     * NH15 gates the load with !flag_data_valid, so the slot becomes a
     * 1-deep FIFO: first byte captured, subsequent stream-overflow bytes
     * dropped.  Firmware here does ONE CTRL=FAST_READ per byte, reading
     * exactly the first byte at each address.
     *
     * Sequence per byte (auto-terminate via NH10, no RDEN_DROP):
     *   1. DC_RESET pulse + delay (clear flag, reset cntr to known state)
     *   2. *DP_ADDR = base + i
     *   3. *DP_CTRL = DC_FAST_READ
     *   4. wait flag_data_valid=1 (= STATUS.b1)
     *   5. byte = *DP_DATAOUT (read clears flag)
     *   6. *DP_CTRL = 0    (NH10 auto-terminate)
     *   7. wait busy=0
     *
     * Expected behavior with NH15:
     *   - Bytes deterministic across boots + across iterations
     *   - E byte_i at addr 0..3 should match the first 4 bytes of the
     *     factory ALINX bitstream at flash offset 0
     *   - Without NH15 (refutation case): bytes would still race because
     *     the megafunction streams during firmware's MMIO setup overhead
     *     for steps 4-6
     * ================================================================= */
    /* Plan B reverify 2026-05-18: read addr 0x20..0x2F instead of 0..3.
     * EPCS dump revealed flash bytes 0..0x1F are all 0xff (factory ALINX
     * bitstream header padding) — so prior "Plan B all 0xff" runs could
     * not distinguish (a) wrapper-silicon-broken from (b) wrapper-OK
     * reading real blank bytes.  At 0x20+ the bitstream has real content
     * (dump byte 0x20 = 0x56 0xef 0xef 0xef ...), so this distinguishes. */
    uart_puts("[P] --- Phase E: Plan B reverify @0x20 ---\r\n");

    for (uint32_t i = 0; i < 16u; i++) {
        uint32_t a = 0x20u + i;

        /* Step 1: reset + delay (NH13 stretcher = 16 sysclk; 32 sw_iters
         * is comfortably more than that). */
        *DP_CTRL = DC_RESET;
        for (volatile int d = 0; d < 32; d++) { /* stretcher delay */ }

        /* Step 2: addr */
        *DP_ADDR = a;

        /* Step 3: start FAST_READ */
        *DP_CTRL = DC_FAST_READ;

        /* Step 4: wait DV */
        uint32_t s = 0;
        uint32_t wi;
        for (wi = 0; wi < 1000000u; wi++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }

        uart_puts("[P] E addr=");
        uart_puthex32(a);
        uart_puts(" wait_dv wi=");
        uart_puthex32(wi);
        uart_puts(" STATUS=");
        uart_puthex32(s);

        if (s & 0x2u) {
            /* Step 5: read DATAOUT (clears flag) */
            uint32_t b = *DP_DATAOUT;
            uart_puts(" DATAOUT=");
            uart_puthex32(b);
            uart_puts("\r\n");
        } else {
            uart_puts(" TIMEOUT\r\n");
            /* Don't break — still need to clear CTRL so megafunction
             * releases for next iteration. */
        }

        /* Step 6: clear CTRL (NH10 auto-terminate) */
        *DP_CTRL = 0;

        /* Step 7: wait busy=0 */
        for (wi = 0; wi < 10000u; wi++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
        /* Don't print release wait — keep trace compact. */
    }

    /* =================================================================
     * Phase F — NH16 phantom-byte skip (NH15 + dummy-byte discard)
     *
     * Phase E found that with NH15 latch-lock, byte 0 of every FAST_READ
     * op is deterministically 0xff regardless of address — explained by
     * the fast_read opcode protocol: 0x0B + 24-bit addr + 1 DUMMY byte
     * + data bytes.  The megafunction's data_valid pulses on the dummy
     * byte (MISO floats high during dummy clock period → 0xff).  NH15
     * locks that phantom.
     *
     * NH16 firmware-level fix: after CTRL=FAST_READ, read DATAOUT once
     * to consume + discard the phantom byte (clears flag_data_valid),
     * then wait for the next DV pulse which is the real first byte at
     * the requested address.
     *
     * Cross-check vs Phase D iter 1 (addr=0): D1 sequence was
     * ff, 0x12, 0x82, 0x5c — the 0xff is the phantom, 0x12 is the real
     * first byte at flash offset 0.  Phase F at addr=0 SHOULD return
     * 0x12; at addr=1 should return 0x82; at addr=2 should return 0x5c;
     * etc. (if intra-boot deterministic).
     *
     * Sequence per byte:
     *   1. DC_RESET pulse + delay
     *   2. *DP_ADDR = base + i
     *   3. *DP_CTRL = DC_FAST_READ
     *   4. wait DV  (phantom dummy)
     *   5. (void)*DP_DATAOUT  → discards phantom, clears flag
     *   6. wait DV  (real first byte at addr)
     *   7. byte = *DP_DATAOUT
     *   8. *DP_CTRL = 0  (NH10 auto-terminate)
     *   9. wait busy=0
     * ================================================================= */
    uart_puts("[P] --- Phase F: NH16 phantom-skip one-byte-per-op @0 ---\r\n");

    for (uint32_t i = 0; i < 4u; i++) {
        uint32_t a = i;

        /* Step 1: reset + delay */
        *DP_CTRL = DC_RESET;
        for (volatile int d = 0; d < 32; d++) { /* stretcher delay */ }

        /* Step 2: addr */
        *DP_ADDR = a;

        /* Step 3: start FAST_READ */
        *DP_CTRL = DC_FAST_READ;

        /* Step 4: wait phantom DV */
        uint32_t s = 0;
        uint32_t wi;
        for (wi = 0; wi < 1000000u; wi++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }
        if (!(s & 0x2u)) {
            uart_puts("[P] F addr=");
            uart_puthex32(a);
            uart_puts(" PHANTOM_TIMEOUT wi=");
            uart_puthex32(wi);
            uart_puts("\r\n");
            *DP_CTRL = 0;
            for (wi = 0; wi < 10000u; wi++) { if (!(*DP_STATUS & 0x1u)) break; }
            continue;
        }

        /* Step 5: discard phantom */
        uint32_t phantom = *DP_DATAOUT;

        /* Step 6: wait real DV */
        uint32_t wi2;
        for (wi2 = 0; wi2 < 1000000u; wi2++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }

        if (s & 0x2u) {
            /* Step 7: read real byte */
            uint32_t b = *DP_DATAOUT;
            uart_puts("[P] F addr=");
            uart_puthex32(a);
            uart_puts(" phantom=");
            uart_puthex32(phantom);
            uart_puts(" REAL=");
            uart_puthex32(b);
            uart_puts(" (phantom_wi=");
            uart_puthex32(wi);
            uart_puts(" real_wi=");
            uart_puthex32(wi2);
            uart_puts(")\r\n");
        } else {
            uart_puts("[P] F addr=");
            uart_puthex32(a);
            uart_puts(" phantom=");
            uart_puthex32(phantom);
            uart_puts(" REAL_TIMEOUT real_wi=");
            uart_puthex32(wi2);
            uart_puts("\r\n");
        }

        /* Step 8: clear CTRL */
        *DP_CTRL = 0;

        /* Step 9: wait busy=0 */
        for (wi = 0; wi < 10000u; wi++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
    }

    /* =================================================================
     * Phase G — WREN + RDSR cycle (Plan B write extension, 2026-05-18)
     *
     * Non-destructive validation of the new opcode paths:
     *   1. RDSR initial — expect WIP=0, WEL=0 (chip idle, write disabled)
     *   2. WREN pulse  — sends 0x06, sets chip's WEL latch
     *   3. RDSR again  — expect WIP=0, WEL=1 (write now enabled but no op
     *                    has triggered the latch to consume)
     *
     * Wrapper CTRL semantics:
     *   b3 (RD_STATUS) is now a PULSE (auto-clear after one MMIO cycle).
     *     FSM enters S_PRE, sends 0x05 + 1 byte read, latches result in
     *     DATAOUT.  Firmware reads DATAOUT to consume.
     *   b5 (WREN) is a PULSE.  FSM enters S_PRE, sends 0x06 only, no
     *     data.  Wrapper returns to IDLE.  No DATAOUT update.
     * ================================================================= */
    #define DC_WREN        (1u << 5)
    #define DC_SEC_ERASE   (1u << 2)
    #define DC_WRITE       (1u << 1)

    uart_puts("[P] --- Phase G: WREN + RDSR cycle ---\r\n");

    /* G1: initial RDSR */
    *DP_CTRL = DC_RD_STATUS;
    {
        uint32_t s = 0; uint32_t wi;
        for (wi = 0; wi < 100000u; wi++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }
        uart_puts("[P] G1 initial RDSR wi=");
        uart_puthex32(wi);
        if (s & 0x2u) {
            uint32_t sr = *DP_DATAOUT;
            uart_puts(" RDSR=");
            uart_puthex32(sr);
            uart_puts(" (WIP=");
            uart_puthex32(sr & 1u);
            uart_puts(" WEL=");
            uart_puthex32((sr >> 1) & 1u);
            uart_puts(")\r\n");
        } else {
            uart_puts(" TIMEOUT\r\n");
        }
        for (wi = 0; wi < 1000u; wi++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
    }

    /* G2: WREN pulse */
    *DP_CTRL = DC_WREN;
    {
        uint32_t wi;
        for (wi = 0; wi < 10000u; wi++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
        uart_puts("[P] G2 WREN done busy_wait_wi=");
        uart_puthex32(wi);
        uart_puts("\r\n");
    }

    /* G3: RDSR after WREN — expect WEL=1 */
    *DP_CTRL = DC_RD_STATUS;
    {
        uint32_t s = 0; uint32_t wi;
        for (wi = 0; wi < 100000u; wi++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }
        uart_puts("[P] G3 RDSR_after_WREN wi=");
        uart_puthex32(wi);
        if (s & 0x2u) {
            uint32_t sr = *DP_DATAOUT;
            uart_puts(" RDSR=");
            uart_puthex32(sr);
            uart_puts(" (WIP=");
            uart_puthex32(sr & 1u);
            uart_puts(" WEL=");
            uart_puthex32((sr >> 1) & 1u);
            uart_puts(")\r\n");
        } else {
            uart_puts(" TIMEOUT\r\n");
        }
        for (wi = 0; wi < 1000u; wi++) {
            if (!(*DP_STATUS & 0x1u)) break;
        }
    }

    /* =================================================================
     * Phase H — SECTOR ERASE @0x100000 (slot 1, blank per EPCS dump
     * 2026-05-18 safety backup; erasing a blank sector is idempotent
     * but exercises the chip's erase path + WIP signaling).
     *
     * Sequence:
     *   1. WREN
     *   2. SEC_ERASE addr=0x100000 (pulse; opcode 0xD8 + 24-bit addr)
     *   3. RDSR busy-poll loop with timeout (tSE max 150 ms; at ~5 µs
     *      per RDSR cycle and 100k iter limit, ~500 ms timeout budget)
     *   4. Final RDSR — expect WIP=0, WEL=0 (chip auto-clears WEL after
     *      successful erase)
     * ================================================================= */
    uart_puts("[P] --- Phase H: SECTOR ERASE @0x100000 ---\r\n");

    /* H1: WREN */
    *DP_CTRL = DC_WREN;
    { uint32_t wi; for (wi = 0; wi < 10000u; wi++) if (!(*DP_STATUS & 0x1u)) break; }

    /* H2: SEC_ERASE */
    *DP_ADDR = 0x00100000u;
    *DP_CTRL = DC_SEC_ERASE;
    { uint32_t wi; for (wi = 0; wi < 10000u; wi++) if (!(*DP_STATUS & 0x1u)) break;
      uart_puts("[P] H2 SEC_ERASE sent busy_wait_wi=");
      uart_puthex32(wi);
      uart_puts("\r\n");
    }

    /* H3: poll WIP until clear (or timeout). Each iteration: RDSR pulse,
     * wait DV, read SR, check WIP. */
    {
        uint32_t iter;
        uint32_t last_sr = 0xFFu;
        for (iter = 0; iter < 200000u; iter++) {
            *DP_CTRL = DC_RD_STATUS;
            uint32_t s = 0; uint32_t wi;
            for (wi = 0; wi < 1000u; wi++) { s = *DP_STATUS; if (s & 0x2u) break; }
            if (!(s & 0x2u)) { last_sr = 0xFEu; break; } /* poll timeout */
            last_sr = *DP_DATAOUT;
            for (wi = 0; wi < 100u; wi++) if (!(*DP_STATUS & 0x1u)) break;
            if (!(last_sr & 0x1u)) break;
            /* small spacing between RDSR cycles */
            for (volatile int d = 0; d < 64; d++) {}
        }
        uart_puts("[P] H3 WIP-poll iter=");
        uart_puthex32(iter);
        uart_puts(" final_RDSR=");
        uart_puthex32(last_sr);
        uart_puts("\r\n");
    }

    /* =================================================================
     * Phase I — PAGE PROGRAM @0x100000 (pattern: DE AD BE EF CA FE BA BE)
     * + readback verify via FAST_READ.
     *
     * Sequence:
     *   1. WREN
     *   2. ADDR := 0x100000, DATAIN := 0xDE, CTRL := WRITE (level set)
     *   3. Wait STATUS.b1=1 (wrapper paused after byte 0)
     *   4. DATAIN := byte_i, pulse SHIFT_BYTES, wait STATUS.b1=1
     *   5. Repeat for bytes 1..7
     *   6. CTRL := 0 (drop write level → wrapper CS-high → chip PP)
     *   7. WIP-poll RDSR loop until clear
     *   8. FAST_READ @0x100000, byte 0..7, compare to pattern
     * ================================================================= */
    static const uint8_t pat[8] = {0xDE,0xAD,0xBE,0xEF,0xCA,0xFE,0xBA,0xBE};
    uart_puts("[P] --- Phase I: PAGE PROGRAM @0x100000 pattern DEADBEEFCAFEBABE ---\r\n");

    /* I1: WREN */
    *DP_CTRL = DC_WREN;
    { uint32_t wi; for (wi = 0; wi < 10000u; wi++) if (!(*DP_STATUS & 0x1u)) break; }

    /* I2: addr + first byte + WRITE level */
    #define DP_DATAIN ((volatile uint32_t *)(DP_BASE + 0x08))
    *DP_ADDR   = 0x00100000u;
    *DP_DATAIN = pat[0];
    *DP_CTRL   = DC_WRITE;

    /* I3: wait for STATUS.b1=1 (wrapper paused; ready for next byte) */
    {
        uint32_t i;
        uint32_t s = 0, wi;
        for (i = 1; i < 8u; i++) {
            for (wi = 0; wi < 1000000u; wi++) {
                s = *DP_STATUS;
                if (s & 0x2u) break;
            }
            uart_puts("[P] I3 byte=");
            uart_puthex32(i - 1u);
            uart_puts(" wait_ready wi=");
            uart_puthex32(wi);
            uart_puts(" STATUS=");
            uart_puthex32(s);
            uart_puts("\r\n");
            if (!(s & 0x2u)) goto i3_fail;
            /* refill DATAIN for next byte + pulse SHIFT_BYTES (clears flag) */
            *DP_DATAIN = pat[i];
            *DP_CTRL = DC_WRITE | DC_SHIFT_BYTES;
        }
        /* Wait for the LAST byte's "ready" signal (byte 7 just shifted) */
        for (wi = 0; wi < 1000000u; wi++) {
            s = *DP_STATUS;
            if (s & 0x2u) break;
        }
        uart_puts("[P] I3 byte=7 wait_ready wi=");
        uart_puthex32(wi);
        uart_puts("\r\n");
        i3_fail: ;
    }

    /* I4: end op (drop write level) — CS rises, chip starts page program */
    *DP_CTRL = 0;
    { uint32_t wi; for (wi = 0; wi < 10000u; wi++) if (!(*DP_STATUS & 0x1u)) break; }

    /* I5: WIP-poll until chip done */
    {
        uint32_t iter;
        uint32_t last_sr = 0xFFu;
        for (iter = 0; iter < 200000u; iter++) {
            *DP_CTRL = DC_RD_STATUS;
            uint32_t s = 0; uint32_t wi;
            for (wi = 0; wi < 1000u; wi++) { s = *DP_STATUS; if (s & 0x2u) break; }
            if (!(s & 0x2u)) { last_sr = 0xFEu; break; }
            last_sr = *DP_DATAOUT;
            for (wi = 0; wi < 100u; wi++) if (!(*DP_STATUS & 0x1u)) break;
            if (!(last_sr & 0x1u)) break;
            for (volatile int d = 0; d < 64; d++) {}
        }
        uart_puts("[P] I5 WIP-poll iter=");
        uart_puthex32(iter);
        uart_puts(" final_RDSR=");
        uart_puthex32(last_sr);
        uart_puts("\r\n");
    }

    /* I6: read back 8 bytes via FAST_READ one-byte-per-op + compare */
    {
        uint32_t i;
        uint32_t match = 0;
        for (i = 0; i < 8u; i++) {
            *DP_CTRL = DC_RESET;
            for (volatile int d = 0; d < 32; d++) {}
            *DP_ADDR = 0x00100000u + i;
            *DP_CTRL = DC_FAST_READ;
            uint32_t s = 0; uint32_t wi;
            for (wi = 0; wi < 1000000u; wi++) { s = *DP_STATUS; if (s & 0x2u) break; }
            uint32_t b = (s & 0x2u) ? *DP_DATAOUT : 0xFFu;
            *DP_CTRL = 0;
            for (wi = 0; wi < 10000u; wi++) if (!(*DP_STATUS & 0x1u)) break;
            uart_puts("[P] I6 addr=0x100000+");
            uart_puthex32(i);
            uart_puts(" got=");
            uart_puthex32(b);
            uart_puts(" want=");
            uart_puthex32(pat[i]);
            if ((b & 0xFFu) == pat[i]) { uart_puts(" OK\r\n"); match++; }
            else                       { uart_puts(" MISMATCH\r\n"); }
        }
        uart_puts("[P] I-verdict match=");
        uart_puthex32(match);
        uart_puts("/8\r\n");
    }

    #undef DP_DATAIN
    #undef DC_WREN
    #undef DC_SEC_ERASE
    #undef DC_WRITE

    uart_puts("[P] diagnostic DONE\r\n");

    #undef DP_BASE
    #undef DP_CTRL
    #undef DP_ADDR
    #undef DP_STATUS
    #undef DP_DATAOUT
    #undef DP_ESTAT
    #undef DC_READ
    #undef DC_RD_STATUS
    #undef DC_SHIFT_BYTES
    #undef DC_RDEN_DROP
    #undef DC_FAST_READ
}

/* Mode 'u': Load U-Boot (original behavior) */
static void mode_uboot(void)
{
    uart_puts("[stage2] Mode: U-Boot loader\r\n");
    uart_puts("[stage2] send U-Boot via xmodem at 115200 baud\r\n");

    uint8_t *dest = (uint8_t *)UBOOT_LOAD_ADDR;
    uint32_t size = xmodem_receive(dest);

    if (size == 0) {
        uart_puts("[stage2] xmodem FAILED\r\n");
        while (1) {}
    }

    uint32_t crc = crc32(dest, size);
    uart_puts("[stage2] size="); uart_puthex32(size);
    uart_puts(" CRC:"); uart_puthex32(crc);
    uart_puts("\r\n");

    int crc_resp = uart_getc_timeout(5000);
    if (crc_resp == NAK) {
        uart_puts("[stage2] CRC MISMATCH — retrying xmodem...\r\n");
        size = xmodem_receive(dest);
        if (size == 0) {
            uart_puts("[stage2] xmodem retry FAILED\r\n");
            while (1) {}
        }
        crc = crc32(dest, size);
        uart_puts("[stage2] retry size="); uart_puthex32(size);
        uart_puts(" CRC:"); uart_puthex32(crc);
        uart_puts("\r\n");
        crc_resp = uart_getc_timeout(5000);
        if (crc_resp != ACK) {
            uart_puts("[stage2] CRC still bad — halting\r\n");
            while (1) {}
        }
    } else if (crc_resp != ACK) {
        uart_puts("[stage2] no CRC response, proceeding anyway\r\n");
    }

    dump_words(UBOOT_LOAD_ADDR, 16);

    uart_puts("[stage2] jumping to SDRAM 0x40000000...\r\n");
    __asm__ volatile ("fence.i" ::: "memory");

    void (*uboot)(void) = (void (*)(void))UBOOT_LOAD_ADDR;
    uboot();
}

/* Mode 'B': switch UART baud. Host protocol:
 *   host:   'B' + u32 target_baud  (at CURRENT baud)
 *   stage2: "BAUD_SWITCH\n"         (at CURRENT baud, TX drained)
 *   stage2: reconfigures UART
 *   stage2: "BAUD_OK\n"             (at NEW baud)
 * On bad baud, stage2 prints "BAUD_BAD\n" and stays at current baud.
 * Host MUST verify BAUD_OK at the new baud within ~1 s; on timeout it
 * should assume the switch failed and fall back. */
static void mode_set_baud(void)
{
    /* Receive u32 target baud (little-endian). Use raw UART so we
     * don't pull in the HAL just for getc. */
    volatile uint32_t *uart_ctrl = (volatile uint32_t *)0xFFF50000UL;
    volatile uint32_t *uart_data = (volatile uint32_t *)0xFFF50004UL;
    #define RX_NEMPTY (1u << 16)
    #define TX_EMPTY  (1u << 18)

    uint32_t baud = 0;
    for (int i = 0; i < 4; i++) {
        while (!(uart_ctrl[0] & RX_NEMPTY)) { }
        baud |= ((uint32_t)(uart_data[0] & 0xFF)) << (8 * i);
    }

    if (baud < 9600 || baud > 2000000) {
        uart_puts("BAUD_BAD\n");
        return;
    }

    uart_puts("BAUD_SWITCH\n");
    /* Wait for TX FIFO to drain before changing the divider. */
    while (!(uart_ctrl[0] & TX_EMPTY)) { }
    /* Tiny extra pause so the last stop bit fully clears the PHY. */
    for (volatile int i = 0; i < 2000; i++) { }

    neorv32_uart0_setup(baud, 0);

    /* Wait for a probe byte from the host at the new baud before replying.
     * Host closes+reopens PL2303 (~350 ms) during which any TX would be
     * lost. Host sends 'P' until it sees BAUD_OK. */
    while (!(uart_ctrl[0] & RX_NEMPTY)) { }
    (void)uart_data[0];
    uart_puts("BAUD_OK\n");
}

/* Mode 'b': Load Linux from SD card blob (header @ LBA 0).
 * Field order MUST match host/sd_layout.py build_header():
 *   [0..8)   magic
 *   [8..32)  image_sz, dtb_sz, initrd_sz, image_lba, dtb_lba, initrd_lba
 *   [32..48) layout_version, image_max_sec, dtb_max_sec, initrd_max_sec
 *   [48..56) tpu_lba, tpu_sz       (v3+)
 *   [56..64) edits_lba, edits_sz   (v4+; was reserved in v3)
 */
struct sd_boot_hdr {
    char     magic[8];      /* "NEOLNX\0\0" */
    uint32_t image_sz;
    uint32_t dtb_sz;
    uint32_t initrd_sz;
    uint32_t image_lba;     /* usually 1 */
    uint32_t dtb_lba;
    uint32_t initrd_lba;
    uint32_t layout_version; /* 3 = TPU slot; 4 = + edits.bin slot */
    uint32_t image_max_sec;
    uint32_t dtb_max_sec;
    uint32_t initrd_max_sec;
    uint32_t tpu_lba;       /* v3: usually 8009 */
    uint32_t tpu_sz;        /* v3: bytes (368,011 for EP4CE6 RBF) */
    uint32_t edits_lba;     /* v4: usually 8729 */
    uint32_t edits_sz;      /* v4: bytes; 0 = no edit list */
};

static void __attribute__((noreturn)) jump_to_kernel(void)
{
    __asm__ volatile ("fence.i" ::: "memory");
    __asm__ volatile (
        "li a0, 0\n"
        "li a1, %0\n"
        "li t0, %1\n"
        "jr t0\n"
        :
        : "i"(DTB_LOAD_ADDR), "i"(KERNEL_LOAD_ADDR)
        : "a0", "a1", "t0"
    );
    __builtin_unreachable();
}

static void mode_sd_boot(void)
{
    uart_puts("[stage2] Mode: SD blob boot\r\n");

    /* Init SD and read header at LBA 0 */
    extern int sd_init(void);
    extern int sd_read_block(uint32_t lba, uint8_t *dst);
    extern int sd_read_many(uint32_t lba, uint32_t n, uint8_t *dst);

    if (sd_init()) { uart_puts("[sd] init FAIL\r\n"); while (1) {} }

    static uint8_t hdr_buf[512];
    if (sd_read_block(0, hdr_buf)) {
        uart_puts("[sd] read hdr FAIL\r\n"); while (1) {}
    }

    /* Verify magic "NEOLNX\0\0" */
    const char magic[8] = { 'N','E','O','L','N','X','\0','\0' };
    for (int i = 0; i < 8; i++) {
        if (hdr_buf[i] != (uint8_t)magic[i]) {
            uart_puts("[sd] bad magic\r\n"); while (1) {}
        }
    }

    struct sd_boot_hdr *h = (struct sd_boot_hdr *)hdr_buf;
    uart_puts("[sd] image_sz="); uart_puthex32(h->image_sz);
    uart_puts(" dtb_sz=");       uart_puthex32(h->dtb_sz);
    uart_puts(" initrd_sz=");    uart_puthex32(h->initrd_sz);
    uart_puts("\r\n");

    uint32_t img_blks = (h->image_sz  + 511) / 512;
    uint32_t dtb_blks = (h->dtb_sz    + 511) / 512;
    uint32_t ird_blks = (h->initrd_sz + 511) / 512;

    uart_puts("[sd] reading Image\r\n");
    if (sd_read_many(h->image_lba, img_blks, (uint8_t *)KERNEL_LOAD_ADDR)) {
        uart_puts("[sd] img read FAIL\r\n"); while (1) {}
    }
    uart_puts("[sd] reading DTB\r\n");
    if (sd_read_many(h->dtb_lba, dtb_blks, (uint8_t *)DTB_LOAD_ADDR)) {
        uart_puts("[sd] dtb read FAIL\r\n"); while (1) {}
    }
    uart_puts("[sd] reading initrd\r\n");
    if (sd_read_many(h->initrd_lba, ird_blks, (uint8_t *)INITRD_LOAD_ADDR)) {
        uart_puts("[sd] initrd read FAIL\r\n"); while (1) {}
    }

    /* ── RoT measured boot (Option A): hash each payload and compare
     * against golden constants BAKED INTO STAGE2 .rodata (rot_golden.h).
     * Because stage2 lives in IMEM_INIT_FILE, the expected hashes ride
     * into the FPGA bitstream itself — the SD card (and its header)
     * cannot alter them. Swapping the SD for one with self-consistent
     * but different payloads still halts here. Hashes run BEFORE the
     * DTB sentinel patch to avoid measuring a mutated DTB. ── */
    {
        uint32_t H[8];
        const struct {
            const char     *name;
            uint32_t        addr;
            uint32_t        sz;
            const uint32_t *golden;
        } pl[3] = {
            { "IMAGE ", KERNEL_LOAD_ADDR, h->image_sz,  rot_golden_image  },
            { "DTB   ", DTB_LOAD_ADDR,    h->dtb_sz,    rot_golden_dtb    },
            { "INITRD", INITRD_LOAD_ADDR, h->initrd_sz, rot_golden_initrd },
        };
        int any_bad = 0;
        for (int k = 0; k < 3; k++) {
            sha256_hw((const void *)(uintptr_t)pl[k].addr, pl[k].sz, H);
            uart_puts("[rot] "); uart_puts(pl[k].name); uart_puts(" sha256=");
            for (int i = 0; i < 8; i++) uart_puthex32(H[i]);
            int match = 1;
            for (int i = 0; i < 8; i++)
                if (H[i] != pl[k].golden[i]) { match = 0; break; }
            if (match) {
                uart_puts(" [OK]\r\n");
            } else {
                uart_puts(" [MISMATCH] golden=");
                for (int i = 0; i < 8; i++) uart_puthex32(pl[k].golden[i]);
                uart_puts("\r\n");
                any_bad = 1;
            }
        }
        if (any_bad) {
            uart_puts("[!] RoT: measurement mismatch vs bitstream golden"
                      " — halting boot\r\n");
            while (1) { }
        }
    }

    /* DTB fixup: patch chosen/linux,initrd-end sentinel 0xC0DEDEAD with
     * the real end address (start + initrd_sz). FDT cells are big-endian. */
    {
        uint32_t real_end = INITRD_LOAD_ADDR + h->initrd_sz;
        uint8_t *dtb = (uint8_t *)DTB_LOAD_ADDR;
        uint32_t dtb_len = dtb_blks * 512;
        /* Sentinel in big-endian byte order */
        const uint8_t sent[4] = { 0xC0, 0xDE, 0xDE, 0xAD };
        int patched = 0;
        for (uint32_t i = 0; i + 4 <= dtb_len; i++) {
            if (dtb[i]   == sent[0] && dtb[i+1] == sent[1] &&
                dtb[i+2] == sent[2] && dtb[i+3] == sent[3]) {
                dtb[i+0] = (real_end >> 24) & 0xFF;
                dtb[i+1] = (real_end >> 16) & 0xFF;
                dtb[i+2] = (real_end >>  8) & 0xFF;
                dtb[i+3] = (real_end      ) & 0xFF;
                patched++;
            }
        }
        uart_puts("[sd] initrd-end=");
        uart_puthex32(real_end);
        uart_puts(" patched=");
        uart_puthex32((uint32_t)patched);
        uart_puts("\r\n");
        if (patched != 1) {
            uart_puts("[!] DTB sentinel not found — halting\r\n");
            while (1) {}
        }
    }

    uart_puts("[stage2] Kernel header:\r\n");
    dump_words(KERNEL_LOAD_ADDR, 4);
    uart_puts("[stage2] Booting Linux from SD...\r\n");
    jump_to_kernel();
}

/* Mode 't' (Phase 1+3 of ROT→TPU EPCS handoff plan):
 *   1. SDRAM scratch test at TPU_SCRATCH_ADDR (pre-flight, audit #7).
 *   2. Read SD header at LBA 0; verify magic + layout_version >= 3.
 *   3. Read TPU.rbf from h->tpu_lba (368 KB) into TPU_SCRATCH_ADDR.
 *   4. Hash via wb_sha256 → compare to baked rot_golden_tpu_bitstream
 *      (trust gate; reject before any EPCS touch).
 *   5. Idempotent check: read EPCS slot 1 (EPCS_TPU_BASE..+tpu_sz) into
 *      EPCS_READBACK_ADDR, SHA-256, compare to source SHA.  Skip the
 *      write if already up-to-date (audit #5).
 *   6. Else: epcs_write_image() → read-back via epcs_fast_read →
 *      SHA-256 verify.  Halts on any failure (audit #2).
 *   7. mode_t does NOT reconfig — that's mode_g's job.  Halts after
 *      verify for the operator to inspect or power-cycle.
 */
static void mode_tpu_verify(void)
{
    uart_puts("[stage2] Mode: TPU bitstream verify + EPCS persist (Phase 1+3)\r\n");

    if (!sdram_test_scratch()) {
        uart_puts("[!] SDRAM scratch test FAIL — refusing to proceed\r\n");
        while (1) {}
    }

    extern int sd_init(void);
    extern int sd_read_block(uint32_t lba, uint8_t *dst);
    extern int sd_read_many(uint32_t lba, uint32_t n, uint8_t *dst);

    if (sd_init()) { uart_puts("[sd] init FAIL\r\n"); while (1) {} }

    static uint8_t hdr_buf[512];
    if (sd_read_block(0, hdr_buf)) {
        uart_puts("[sd] read hdr FAIL\r\n"); while (1) {}
    }

    /* Verify magic "NEOLNX\0\0" — same gate as mode_sd_boot. */
    const char magic[8] = { 'N','E','O','L','N','X','\0','\0' };
    for (int i = 0; i < 8; i++) {
        if (hdr_buf[i] != (uint8_t)magic[i]) {
            uart_puts("[sd] bad magic\r\n"); while (1) {}
        }
    }

    struct sd_boot_hdr *h = (struct sd_boot_hdr *)hdr_buf;
    if (h->layout_version < 3) {
        uart_puts("[!] layout_version="); uart_puthex32(h->layout_version);
        uart_puts(" < 3 — re-pack SD with sd_pack.py from "
                  "neorv32_rot v3+ to get TPU slot\r\n");
        while (1) {}
    }
    if (h->tpu_sz == 0) {
        uart_puts("[!] header tpu_sz=0 — SD packed without --tpu-rbf\r\n");
        while (1) {}
    }
    uart_puts("[sd] tpu_lba="); uart_puthex32(h->tpu_lba);
    uart_puts(" tpu_sz=");      uart_puthex32(h->tpu_sz);
    uart_puts("\r\n");

    uint32_t tpu_blks = (h->tpu_sz + 511) / 512;
    uart_puts("[sd] reading TPU.rbf\r\n");
    if (sd_read_many(h->tpu_lba, tpu_blks, (uint8_t *)TPU_SCRATCH_ADDR)) {
        uart_puts("[!] SD read FAIL lba="); uart_puthex32(h->tpu_lba);
        uart_puts("\r\n"); while (1) {}
    }

    /* Hash + compare to BAKED golden — same convention as mode_sd_boot.
     * Hash covers tpu_sz bytes exactly (not the 512-byte-padded slot). */
    uint32_t H[8];
    sha256_hw((const void *)(uintptr_t)TPU_SCRATCH_ADDR, h->tpu_sz, H);
    uart_puts("[rot] TPU sha256=");
    for (int i = 0; i < 8; i++) uart_puthex32(H[i]);
    int match = 1;
    for (int i = 0; i < 8; i++)
        if (H[i] != rot_golden_tpu_bitstream[i]) { match = 0; break; }
    if (!match) {
        uart_puts(" [MISMATCH] golden=");
        for (int i = 0; i < 8; i++) uart_puthex32(rot_golden_tpu_bitstream[i]);
        uart_puts("\r\n[!] TPU SHA mismatch — refusing EPCS write\r\n");
        while (1) {}
    }
    uart_puts(" [OK]\r\n");
    uart_puts("[rot] Phase 1 SD-side SHA verified.\r\n");

    /* === Phase 3: idempotent EPCS write + read-back SHA verify === */
    uint8_t *rb = (uint8_t *)EPCS_READBACK_ADDR;
    uint32_t Hflash[8];

    uart_puts("[rot] EPCS slot 1 idempotency check (read ");
    uart_puthex32(h->tpu_sz); uart_puts(" B @"); uart_puthex32(EPCS_TPU_BASE);
    uart_puts(")\r\n");
    epcs_fast_read(EPCS_TPU_BASE, h->tpu_sz, rb);
    sha256_hw(rb, h->tpu_sz, Hflash);
    uart_puts("[rot] EPCS sha256=");
    for (int i = 0; i < 8; i++) uart_puthex32(Hflash[i]);
    int already = 1;
    for (int i = 0; i < 8; i++) if (Hflash[i] != H[i]) { already = 0; break; }
    if (already) {
        uart_puts(" [MATCH] — slot already up-to-date, skipping write\r\n");
        uart_puts("[rot] Phase 3 complete (idempotent skip).\r\n");
    } else {
        uart_puts(" [MISMATCH] — writing image\r\n");
        int rc = epcs_write_image(EPCS_TPU_BASE,
                                  (const uint8_t *)TPU_SCRATCH_ADDR,
                                  h->tpu_sz);
        if (rc != 0) {
            uart_puts("[!] epcs_write_image FAIL rc=");
            uart_puthex32((uint32_t)rc);
            uart_puts("\r\n"); while (1) {}
        }
        uart_puts("[rot] write OK — reading back for SHA verify\r\n");
        epcs_fast_read(EPCS_TPU_BASE, h->tpu_sz, rb);
        sha256_hw(rb, h->tpu_sz, Hflash);
        uart_puts("[rot] EPCS sha256=");
        for (int i = 0; i < 8; i++) uart_puthex32(Hflash[i]);
        int verify = 1;
        for (int i = 0; i < 8; i++) if (Hflash[i] != H[i]) { verify = 0; break; }
        if (!verify) {
            uart_puts(" [VERIFY FAIL] — EPCS persist broken\r\n");
            while (1) {}
        }
        uart_puts(" [VERIFY OK]\r\n");
        uart_puts("[rot] Phase 3 complete — EPCS slot 1 written + verified.\r\n");
    }

    uart_puts("[rot] mode 't' done.  Power-cycle or run 'g' to exercise slot 1.\r\n");
    while (1) {}
}

/* Mode 'g' (Phase 8 — Track B: on-chip LUT mask editor).
 *
 * Steps (per docs/plan.md §Phase 8):
 *   1.  Read base.rbf from SD slot (TPU slot, h->tpu_lba) into SDRAM.
 *   2.  Read edits.bin from SD slot (h->edits_lba) into SDRAM.
 *   2a. Integrity-gate edits.bin: magic + version + CRC-32 (the gate
 *       documented in plan §Phase 8 — closes the "frame-CRC repair
 *       legitimises corrupted edit" hole).
 *   3.  SHA-256 verify base.rbf vs rot_golden_tpu_bitstream (same baked
 *       golden mode_t uses — base for mode_g IS the canonical TPU.rbf).
 *   5.  For each record: lut_apply_with_canon + dirty-frame marking.
 *   6.  lc_patch_rbf_crc_frames — only dirty frames.
 *   7.  SHA-256 of the resulting RBF → print to UART (informational;
 *       no golden compare — the output is design-time-unknown).
 *   8.  Idempotent EPCS slot 1 read + SHA-compare to result; skip
 *       write if already up-to-date (idempotency check).
 *   9.  Else: epcs_write_image → epcs_fast_read + SHA-256 verify.
 *   10. epcs_remote_reconfig(EPCS_TPU_BASE) — point of no return; FPGA
 *       reconfigures from slot 1 (NOT page 0).
 */

/* Header laid down by host/gen_edits.py.  Field order MUST mirror
 * pack_edits() in host/gen_edits.py. */
struct edits_hdr {
    uint32_t magic;       /* 0x54494445 ('EDIT' written big-endian on wire) */
    uint32_t version;     /* 1 */
    uint32_t n_records;
    uint32_t crc32;       /* CRC-32/ISO-HDLC over [version|n_records|records] */
};

struct edit_rec {
    uint16_t x;
    uint16_t y;
    uint16_t n;
    uint16_t mask;
};

#define EDITS_MAGIC    0x54494445u  /* little-endian u32 of 'E','D','I','T' */
#define EDITS_VERSION  1u

static void mode_generate(void)
{
    uart_puts("[stage2] Mode: generate (Plan C-1 v2 — SD → TPU LUT loader)\r\n");

    extern int sd_init(void);
    extern int sd_read_block(uint32_t lba, uint8_t *dst);
    extern int sd_read_many(uint32_t lba, uint32_t n, uint8_t *dst);

    if (sd_init()) { uart_puts("[sd] init FAIL\r\n"); while (1) {} }

    static uint8_t hdr_buf[512];
    if (sd_read_block(0, hdr_buf)) {
        uart_puts("[sd] read hdr FAIL\r\n"); while (1) {}
    }

    /* Magic + layout version */
    const char magic[8] = { 'N','E','O','L','N','X','\0','\0' };
    for (int i = 0; i < 8; i++) {
        if (hdr_buf[i] != (uint8_t)magic[i]) {
            uart_puts("[sd] bad magic\r\n"); while (1) {}
        }
    }
    struct sd_boot_hdr *h = (struct sd_boot_hdr *)hdr_buf;
    if (h->layout_version < 4) {
        uart_puts("[!] layout_version="); uart_puthex32(h->layout_version);
        uart_puts(" < 4 — re-pack SD with sd_pack.py from "
                  "neorv32_rot v4+ to get edits.bin slot\r\n");
        while (1) {}
    }
    /* C-1 v2: tpu_sz is no longer load-bearing — TPU is inside the running
     * bitstream so there's no separate base.rbf to load.  Field is allowed
     * to be 0 or non-zero (the SD might still be packed in Phase 8 layout
     * for backward-compat).  Only edits.bin matters. */
    if (h->edits_sz == 0) {
        uart_puts("[!] header edits_sz=0 — SD packed without --edits;"
                  " re-pack with host/gen_edits.py output\r\n");
        while (1) {}
    }
    if (h->edits_sz < sizeof(struct edits_hdr)) {
        uart_puts("[!] edits_sz="); uart_puthex32(h->edits_sz);
        uart_puts(" < edits_hdr — corrupt header field\r\n");
        while (1) {}
    }

    uart_puts("[sd] tpu_lba=");   uart_puthex32(h->tpu_lba);
    uart_puts(" tpu_sz=");        uart_puthex32(h->tpu_sz);
    uart_puts(" edits_lba=");     uart_puthex32(h->edits_lba);
    uart_puts(" edits_sz=");      uart_puthex32(h->edits_sz);
    uart_puts("\r\n");

    /* === Step 1 (C-1 v2): SKIPPED — no base.rbf to load ===
     * Phase 8 read TPU.rbf into SDRAM for bit-flip surgery.  Under
     * Plan C-1 the TPU is embedded in the running bitstream, so this
     * step has no purpose.  tpu_sz field on SD is read but ignored. */

    /* === Step 2: read edits.bin into SDRAM === */
    uint32_t edits_blks = (h->edits_sz + 511) / 512;
    uart_puts("[sd] reading edits.bin\r\n");
    if (sd_read_many(h->edits_lba, edits_blks,
                     (uint8_t *)EDITS_SCRATCH_ADDR)) {
        uart_puts("[!] SD read FAIL lba="); uart_puthex32(h->edits_lba);
        uart_puts("\r\n"); while (1) {}
    }

    /* === Step 2a: integrity gate on edits.bin === */
    const struct edits_hdr *eh =
        (const struct edits_hdr *)EDITS_SCRATCH_ADDR;
    if (eh->magic != EDITS_MAGIC) {
        uart_puts("[!] edits.bin bad magic=");
        uart_puthex32(eh->magic);
        uart_puts(" expected="); uart_puthex32(EDITS_MAGIC);
        uart_puts("\r\n"); while (1) {}
    }
    if (eh->version != EDITS_VERSION) {
        uart_puts("[!] edits.bin version="); uart_puthex32(eh->version);
        uart_puts(" unsupported (want "); uart_puthex32(EDITS_VERSION);
        uart_puts(")\r\n"); while (1) {}
    }
    /* CRC covers [version | n_records | records] — magic is excluded so a
     * partial read of the first 4 bytes can't pass the gate by luck. */
    uint32_t need = sizeof(struct edits_hdr)
                  + (uint32_t)eh->n_records * sizeof(struct edit_rec);
    if (need > h->edits_sz) {
        uart_puts("[!] edits.bin truncated: need="); uart_puthex32(need);
        uart_puts(" have="); uart_puthex32(h->edits_sz);
        uart_puts("\r\n"); while (1) {}
    }
    /* CRC payload = [version | n_records] (offsets 4..12, 8 B)
     *             ∪ [records]            (offsets 16..16+8N).
     * The `crc32` field at offset 12 is the gap — including it in the
     * payload would be self-referential. */
    const uint8_t *eb = (const uint8_t *)EDITS_SCRATCH_ADDR;
    uint32_t records_bytes = (uint32_t)eh->n_records
                           * (uint32_t)sizeof(struct edit_rec);
    uint32_t got_crc = crc32_two(eb + 4, 8,
                                 eb + sizeof(struct edits_hdr),
                                 records_bytes);
    if (got_crc != eh->crc32) {
        uart_puts("[!] edits.bin CRC FAIL computed=");
        uart_puthex32(got_crc);
        uart_puts(" expected="); uart_puthex32(eh->crc32);
        uart_puts(" — refusing to apply\r\n");
        while (1) {}
    }
    uart_puts("[rot] edits.bin CRC OK n_records=");
    uart_puthex32(eh->n_records); uart_puts("\r\n");

    /* === Step 3 (C-1 v2): SKIPPED — no base.rbf to SHA-verify ===
     * Phase 8 step 3 verified TPU.rbf vs rot_golden_tpu_bitstream.  In
     * v2 the TPU is in the running bitstream and the trust anchor for
     * the loaded records is the edits.bin CRC-32 (already validated
     * above).  Future hardening: Ed25519 signature over edits.bin. */

    /* === Step 5 (C-1 v2): whitelist-gate + write records to TPU LUT ===
     *
     * Original Phase 8 path used lut_apply_with_canon to bit-flip the
     * in-SDRAM .rbf scratch (then re-CRC and reflash via EPCS).  Under
     * Plan C-1 the TPU is inside the running bitstream, so we instead
     * write each verified record directly into wb_tpu_accel's on-chip
     * LUT memory at 0xF0000040.  lc_init is reused as the whitelist
     * authorization gate — (x,y,n) must still be in the CE6 pin-friendly
     * set, otherwise the record is rejected.  This keeps Phase 7
     * LutCodec semantics load-bearing for the trust chain even though
     * no .rbf is being modified.
     *
     * Record packing (firmware-side convention, BRAM stores 32 bits
     * verbatim per tpu_accel.v):
     *   [31:16] mask
     *   [15:11] n[4:0]
     *   [10: 5] y[5:0]
     *   [ 4: 0] x[4:0]
     */
    if (eh->n_records > TPU_LUT_MAX) {
        uart_puts("[!] n_records="); uart_puthex32(eh->n_records);
        uart_puts(" exceeds TPU_LUT_MAX="); uart_puthex32(TPU_LUT_MAX);
        uart_puts(" — refusing partial load\r\n");
        while (1) {}
    }

    const struct edit_rec *recs =
        (const struct edit_rec *)((const uint8_t *)EDITS_SCRATCH_ADDR
                                  + sizeof(struct edits_hdr));
    volatile uint32_t *tpu_lut = (volatile uint32_t *)TPU_LUT_BASE;
    uint32_t applied = 0;
    for (uint32_t i = 0; i < eh->n_records; i++) {
        lut_codec_t lc;
        lc_status_t st = lc_init(&lc, recs[i].x, recs[i].y, recs[i].n);
        if (st != LC_OK) {
            uart_puts("[!] edit#"); uart_puthex32(i);
            uart_puts(" (x="); uart_puthex32(recs[i].x);
            uart_puts(",y="); uart_puthex32(recs[i].y);
            uart_puts(",n="); uart_puthex32(recs[i].n);
            uart_puts(") rejected by lc_init status=");
            uart_puthex32((uint32_t)st);
            uart_puts(" — re-pin to clean column / fix manifest\r\n");
            while (1) {}
        }
        uint32_t packed = ((uint32_t)recs[i].mask << 16)
                        | (((uint32_t)recs[i].n & 0x1Fu) << 11)
                        | (((uint32_t)recs[i].y & 0x3Fu) << 5)
                        | ( (uint32_t)recs[i].x & 0x1Fu);
        tpu_lut[i] = packed;
        applied++;
    }
    uart_puts("[rot] wrote "); uart_puthex32(applied);
    uart_puts(" records to TPU LUT @"); uart_puthex32((uint32_t)TPU_LUT_BASE);
    uart_puts("\r\n");

    /* === Step 6 (C-1 v2): read-back verify ===
     *
     * Prove the writes persisted in the M9K-backed LUT memory by reading
     * each slot and comparing to the expected packed value.  Mismatch
     * could indicate XBUS path issue, BRAM contention, or a record
     * exceeding the 5/6/5/16-bit packing range. */
    uint32_t mismatches = 0;
    for (uint32_t i = 0; i < eh->n_records; i++) {
        uint32_t expected = ((uint32_t)recs[i].mask << 16)
                          | (((uint32_t)recs[i].n & 0x1Fu) << 11)
                          | (((uint32_t)recs[i].y & 0x3Fu) << 5)
                          | ( (uint32_t)recs[i].x & 0x1Fu);
        uint32_t got = tpu_lut[i];
        if (got != expected) {
            uart_puts("[!] verify mismatch i="); uart_puthex32(i);
            uart_puts(" exp="); uart_puthex32(expected);
            uart_puts(" got="); uart_puthex32(got);
            uart_puts("\r\n");
            mismatches++;
        }
    }

    if (mismatches != 0) {
        uart_puts("[!] TPU LUT readback FAIL mismatches=");
        uart_puthex32(mismatches); uart_puts("\r\n");
        while (1) {}
    }
    uart_puts("[rot] TPU LUT readback OK ("); uart_puthex32(applied);
    uart_puts(" entries verified)\r\n");
    uart_puts("[rot] C-1 v2 mode_g complete — dynamic load with trust "
              "anchor demonstrated; no FPGA reconfiguration needed.\r\n");
    /* Legacy Phase 8 steps 6-10 (frame CRC repair / EPCS write / AS REMOTE
     * reconfig) deleted under Plan C-1 — TPU is inside the running
     * bitstream, no second .rbf to write and reconfig into. */
}

/* Mode 'G' (capital): Plan C-1 v4 — Phase 7 σ⁻¹ bit-flip surgery preserved
 *
 * Same SD→CRC→whitelist gate path as mode 'g' (lowercase), but for each
 * record it computes the σ⁻¹-permuted 16-bit pattern using the Phase 7
 * LutCodec math (lc_init derives the per-position σ⁻¹ permutation, then
 * we replay the per-set-bit (pair, delta) formula from lut_apply_mask)
 * and stores THAT into the TPU LUT memory, not the raw mask.
 *
 * Why: under Plan C-1 there's no .rbf to bit-flip, but Phase 7's σ⁻¹
 * tables + canon-2input choice + per-bit cell-index math are still the
 * project's novel mathematical contribution.  mode_G replays that math
 * end-to-end, producing LUT entries that are the exact 16-cell patterns
 * lut_apply_mask would have XOR'd into a zero-baseline .rbf.  Same
 * trust chain (CRC + whitelist + readback), same math, no .rbf.
 *
 * Storage layout (differs from mode 'g'):
 *   [31:16] = σ⁻¹(mask)  — 16-cell pattern (Phase 7 math output)
 *   [15:11] = n[4:0]
 *   [10: 5] = y[5:0]
 *   [ 4: 0] = x[4:0]
 *
 * mode_c (LUT-driven compute) reads bits [23:16] for the PE weight byte,
 * which under this packing is σ⁻¹(mask)[7:0] — so the same compute path
 * that worked for mode 'g' also exercises σ⁻¹ when fed by mode 'G'. */
static void mode_generate_classic(void)
{
    uart_puts("[stage2] Mode: generate-CLASSIC (Plan C-1 v4 — σ⁻¹ surgery)\r\n");

    extern int sd_init(void);
    extern int sd_read_block(uint32_t lba, uint8_t *dst);
    extern int sd_read_many(uint32_t lba, uint32_t n, uint8_t *dst);

    if (sd_init()) { uart_puts("[sd] init FAIL\r\n"); while (1) {} }

    static uint8_t hdr_buf[512];
    if (sd_read_block(0, hdr_buf)) {
        uart_puts("[sd] read hdr FAIL\r\n"); while (1) {}
    }

    /* Magic + layout version (Phase 8 trust gate) */
    const char magic[8] = { 'N','E','O','L','N','X','\0','\0' };
    for (int i = 0; i < 8; i++) {
        if (hdr_buf[i] != (uint8_t)magic[i]) {
            uart_puts("[sd] bad magic\r\n"); while (1) {}
        }
    }
    struct sd_boot_hdr *h = (struct sd_boot_hdr *)hdr_buf;
    if (h->layout_version < 4) {
        uart_puts("[!] layout v<4\r\n"); while (1) {}
    }
    if (h->edits_sz == 0 || h->edits_sz < sizeof(struct edits_hdr)) {
        uart_puts("[!] edits_sz invalid\r\n"); while (1) {}
    }

    /* Read edits.bin */
    uint32_t edits_blks = (h->edits_sz + 511) / 512;
    if (sd_read_many(h->edits_lba, edits_blks, (uint8_t *)EDITS_SCRATCH_ADDR)) {
        uart_puts("[!] SD read FAIL\r\n"); while (1) {}
    }

    /* Phase 8 CRC-32 + Phase 8 magic/version gate */
    const struct edits_hdr *eh = (const struct edits_hdr *)EDITS_SCRATCH_ADDR;
    if (eh->magic != EDITS_MAGIC) {
        uart_puts("[!] edits.bin bad magic\r\n"); while (1) {}
    }
    if (eh->version != EDITS_VERSION) {
        uart_puts("[!] edits.bin version mismatch\r\n"); while (1) {}
    }
    uint32_t need = sizeof(struct edits_hdr)
                  + (uint32_t)eh->n_records * sizeof(struct edit_rec);
    if (need > h->edits_sz) {
        uart_puts("[!] edits.bin truncated\r\n"); while (1) {}
    }
    const uint8_t *eb = (const uint8_t *)EDITS_SCRATCH_ADDR;
    uint32_t records_bytes = (uint32_t)eh->n_records * (uint32_t)sizeof(struct edit_rec);
    uint32_t got_crc = crc32_two(eb + 4, 8,
                                 eb + sizeof(struct edits_hdr),
                                 records_bytes);
    if (got_crc != eh->crc32) {
        uart_puts("[!] edits.bin CRC FAIL\r\n"); while (1) {}
    }
    uart_puts("[rot] edits.bin CRC OK n_records=");
    uart_puthex32(eh->n_records); uart_puts("\r\n");

    if (eh->n_records > TPU_LUT_MAX) {
        uart_puts("[!] n_records exceeds TPU_LUT_MAX\r\n"); while (1) {}
    }

    /* Per-record: lc_init -> Phase 7 σ⁻¹ math -> pack -> TPU LUT */
    const struct edit_rec *recs =
        (const struct edit_rec *)((const uint8_t *)EDITS_SCRATCH_ADDR
                                  + sizeof(struct edits_hdr));
    volatile uint32_t *tpu_lut = (volatile uint32_t *)TPU_LUT_BASE;
    uint32_t applied = 0;
    for (uint32_t i = 0; i < eh->n_records; i++) {
        lut_codec_t lc;
        lc_status_t st = lc_init(&lc, recs[i].x, recs[i].y, recs[i].n);
        if (st != LC_OK) {
            uart_puts("[!] edit#"); uart_puthex32(i);
            uart_puts(" rejected by lc_init status=");
            uart_puthex32((uint32_t)st); uart_puts("\r\n");
            while (1) {}
        }

        /* Phase 7 math: replay lut_apply_mask's per-bit cell-index
         * derivation, accumulating a 16-bit permuted pattern.  This is
         * what would have been XOR'd into the rbf if we were doing
         * .rbf surgery (zero-baseline -> σ⁻¹(mask)). */
        uint16_t permuted = 0;
        for (uint32_t b = 0; b < 16; b++) {
            if (!(((uint32_t)recs[i].mask >> b) & 1u)) continue;
            uint32_t f0 = (b >> lc.sigma[0]) & 1u;
            uint32_t f1 = (b >> lc.sigma[1]) & 1u;
            uint32_t f2 = (b >> lc.sigma[2]) & 1u;
            uint32_t f3 = (b >> lc.sigma[3]) & 1u;
            uint32_t pair  = ((1u - f0) << 2) | ((1u - f1) << 1) | (1u - f2);
            uint32_t da    = f3 ^ (1u - f2);
            uint32_t delta = lc.k_odd ? (1u - da) : da;
            uint32_t cell_idx = pair * 2u + delta;   /* [0..15] */
            permuted |= (uint16_t)(1u << cell_idx);
        }

        uint32_t packed = ((uint32_t)permuted << 16)
                        | (((uint32_t)recs[i].n & 0x1Fu) << 11)
                        | (((uint32_t)recs[i].y & 0x3Fu) << 5)
                        | ( (uint32_t)recs[i].x & 0x1Fu);
        tpu_lut[i] = packed;
        applied++;
    }
    uart_puts("[rot] wrote "); uart_puthex32(applied);
    uart_puts(" σ⁻¹-permuted records to TPU LUT\r\n");

    /* Readback verify (recompute σ⁻¹ in the same way) */
    uint32_t mismatches = 0;
    for (uint32_t i = 0; i < eh->n_records; i++) {
        lut_codec_t lc;
        lc_init(&lc, recs[i].x, recs[i].y, recs[i].n);
        uint16_t expected_permuted = 0;
        for (uint32_t b = 0; b < 16; b++) {
            if (!(((uint32_t)recs[i].mask >> b) & 1u)) continue;
            uint32_t f0 = (b >> lc.sigma[0]) & 1u;
            uint32_t f1 = (b >> lc.sigma[1]) & 1u;
            uint32_t f2 = (b >> lc.sigma[2]) & 1u;
            uint32_t f3 = (b >> lc.sigma[3]) & 1u;
            uint32_t pair  = ((1u - f0) << 2) | ((1u - f1) << 1) | (1u - f2);
            uint32_t da    = f3 ^ (1u - f2);
            uint32_t delta = lc.k_odd ? (1u - da) : da;
            uint32_t cell_idx = pair * 2u + delta;
            expected_permuted |= (uint16_t)(1u << cell_idx);
        }
        uint32_t expected = ((uint32_t)expected_permuted << 16)
                          | (((uint32_t)recs[i].n & 0x1Fu) << 11)
                          | (((uint32_t)recs[i].y & 0x3Fu) << 5)
                          | ( (uint32_t)recs[i].x & 0x1Fu);
        uint32_t got = tpu_lut[i];
        if (got != expected) mismatches++;
    }

    if (mismatches != 0) {
        uart_puts("[!] σ⁻¹ readback FAIL mismatches=");
        uart_puthex32(mismatches); uart_puts("\r\n");
        while (1) {}
    }
    uart_puts("[rot] σ⁻¹ readback OK ("); uart_puthex32(applied);
    uart_puts(" entries)\r\n");
    uart_puts("[rot] C-1 v4 mode_G complete — Phase 7 σ⁻¹ math applied "
              "per record; no .rbf surgery, full trust chain preserved.\r\n");
}

/* Mode 'c': Plan C-1 v3 — LUT-driven TPU compute demo
 *
 * Exercises the v3 hardware path that auto-loads PE weights from the
 * first 16 LUT entries (CTRL[8] triggers an FSM in tpu_accel that
 * reads LUT[0..15][23:16] and drives the existing load_weight
 * machinery).  Bits [23:16] of each LUT entry match mask[7:0] in the
 * firmware-side packing convention for mode_g records, so weights
 * vary record-to-record.
 *
 * Sequence:
 *   1. Clear accumulators (CTRL[4]=1)
 *   2. Trigger LUT->PE auto-load (CTRL[8]=1)
 *   3. Poll STATUS[1] (lut_load_busy) until 0
 *   4. Write X_IN with packed signed int8 inputs
 *   5. Start compute (CTRL[0]=1)
 *   6. Poll STATUS[0] (done) until 1
 *   7. Read RES0..RES3 (each is sum of x_k * w_k_row across 4 PEs)
 *
 * Demo intent: after mode_g loads a new edits.bin, mode_c output
 * reflects the loaded data — proving the SD->LUT load actually
 * changes TPU compute behavior, not just stored state. */
/* mode_fabric_surgery — Plan C-1 v5 mode H: SD-driven σ⁻¹ surgery on the
 * page-0 .rbf, written to EPCS slot 1 for user-mediated cold-boot
 * promotion (openFPGALoader slot 1 -> slot 0).  This is the reintroduction
 * of the Phase 8 .rbf-flipping path that was dropped under C-1 v2 in
 * favor of on-chip TPU LUT memory; here we DO touch fabric configuration.
 *
 * First-ship scope is SYMMETRIC MASKS ONLY ({0x0000, 0xFFFF}).  Reason:
 * Quartus 21.1 Lite silently drops LCCOMB location_assignments, so the
 * original M0-M4 in-iron sentinel validation can't run — see
 * [[feedback-quartus-lite-no-lccomb-lock]] in memory.  For symmetric
 * masks H1 vs H2 distinction is unobservable (σ permutes identical
 * cells), so codec correctness is implicitly validated by existing
 * mode g/G silicon evidence.  Asymmetric masks are gated until the
 * toolchain limitation is resolved.
 *
 * Sequence:
 *   1. SD boot header (NEOLNX magic + layout v4+).  Same gate as mode_g.
 *   2. Read edits.bin into SDRAM.
 *   3. Integrity gate: magic + version + n_records + CRC-32 over
 *      [version|n_records|records].
 *   4. Pre-flight reject: mask ∉ {0x0000, 0xFFFF} OR (x,y,n) not in
 *      pin-friendly whitelist (lc_init dry-run).  Refuse-and-halt
 *      before touching EPCS.
 *   5. epcs_fast_read(0, MODE_H_RBF_BYTES) → page 0 .rbf into SDRAM.
 *   6. For each record: lut_apply_with_canon onto in-SDRAM .rbf +
 *      lc_mark_dirty into the 216-byte frame bitmap.
 *   7. lc_patch_rbf_crc_frames(rbf, dirty) — recompute CRC-16 for the
 *      frames the σ⁻¹ XORs touched (frames 25..1751, dirty subset only).
 *   8. SHA-256 of edited .rbf → UART log.
 *   9. Read current slot 1 → SHA-256; if equal to edited, skip write
 *      (idempotent — running mode H twice with the same edits.bin is
 *      a no-op).
 *  10. Else: epcs_write_image(EPCS_TPU_BASE, ...) + readback SHA-256
 *      verify.  No AS REMOTE — user manually copies slot 1 → slot 0
 *      via openFPGALoader and power-cycles.  Slot 0 remains safe
 *      throughout; abortable at any point.
 */
/* EPCS-vs-.rbf bit order: openFPGALoader -f writes .rbf bytes bit-reversed
 * into the EPCS chip, and epcs_fast_read returns the raw EPCS bytes (no
 * reverse) — so the SDRAM buffer after epcs_fast_read is bit-reversed
 * relative to the .rbf format that the Phase 7 lutcodec was designed for.
 * mode_fabric_surgery must bitrev the buffer around the codec call and
 * around the slot-1 readback verify so the σ⁻¹ XOR lands at the right
 * bit positions in the .rbf layout.  Empirically discovered 2026-05-21
 * after first mode H iron run produced byte-mismatch with the host
 * oracle. */
static inline uint8_t mode_h_bitrev8(uint8_t b) {
    b = (uint8_t)((b & 0xF0u) >> 4 | (b & 0x0Fu) << 4);
    b = (uint8_t)((b & 0xCCu) >> 2 | (b & 0x33u) << 2);
    b = (uint8_t)((b & 0xAAu) >> 1 | (b & 0x55u) << 1);
    return b;
}
static void mode_h_bitrev_buf(uint8_t *buf, uint32_t n) {
    for (uint32_t i = 0; i < n; i++) buf[i] = mode_h_bitrev8(buf[i]);
}

static void mode_fabric_surgery(void)
{
    uart_puts("[stage2] Mode: fabric surgery (Plan C-1 v5 mode H — "
              ".rbf σ⁻¹ surgery, EPCS slot 1 staging)\r\n");
    uart_puts("[rot] first-ship scope: symmetric masks {0x0000, 0xFFFF} "
              "only; asymmetric gated by [[feedback-quartus-lite-no-lccomb-lock]]\r\n");

    extern int sd_init(void);
    extern int sd_read_block(uint32_t lba, uint8_t *dst);
    extern int sd_read_many(uint32_t lba, uint32_t n, uint8_t *dst);

    if (sd_init()) { uart_puts("[sd] init FAIL\r\n"); while (1) {} }

    static uint8_t hdr_buf[512];
    if (sd_read_block(0, hdr_buf)) {
        uart_puts("[sd] read hdr FAIL\r\n"); while (1) {}
    }

    /* Magic + layout version — same gate as mode_g. */
    const char magic[8] = { 'N','E','O','L','N','X','\0','\0' };
    for (int i = 0; i < 8; i++) {
        if (hdr_buf[i] != (uint8_t)magic[i]) {
            uart_puts("[sd] bad magic\r\n"); while (1) {}
        }
    }
    struct sd_boot_hdr *h = (struct sd_boot_hdr *)hdr_buf;
    if (h->layout_version < 4) {
        uart_puts("[!] layout_version="); uart_puthex32(h->layout_version);
        uart_puts(" < 4 — re-pack SD with sd_pack.py to get edits.bin slot\r\n");
        while (1) {}
    }
    if (h->edits_sz == 0) {
        uart_puts("[!] header edits_sz=0 — SD packed without --edits;"
                  " re-pack with host/gen_edits_h.py output\r\n");
        while (1) {}
    }
    if (h->edits_sz < sizeof(struct edits_hdr)) {
        uart_puts("[!] edits_sz="); uart_puthex32(h->edits_sz);
        uart_puts(" < edits_hdr — corrupt header field\r\n");
        while (1) {}
    }

    uart_puts("[sd] edits_lba=");  uart_puthex32(h->edits_lba);
    uart_puts(" edits_sz=");       uart_puthex32(h->edits_sz);
    uart_puts("\r\n");

    /* === Step 2: read edits.bin into SDRAM === */
    uint32_t edits_blks = (h->edits_sz + 511) / 512;
    uart_puts("[sd] reading edits.bin\r\n");
    if (sd_read_many(h->edits_lba, edits_blks,
                     (uint8_t *)EDITS_SCRATCH_ADDR)) {
        uart_puts("[!] SD read FAIL lba="); uart_puthex32(h->edits_lba);
        uart_puts("\r\n"); while (1) {}
    }

    /* === Step 3: integrity gate on edits.bin (magic + version + CRC-32). */
    const struct edits_hdr *eh =
        (const struct edits_hdr *)EDITS_SCRATCH_ADDR;
    if (eh->magic != EDITS_MAGIC) {
        uart_puts("[!] edits.bin bad magic="); uart_puthex32(eh->magic);
        uart_puts("\r\n"); while (1) {}
    }
    if (eh->version != EDITS_VERSION) {
        uart_puts("[!] edits.bin version="); uart_puthex32(eh->version);
        uart_puts(" unsupported\r\n"); while (1) {}
    }
    uint32_t need = sizeof(struct edits_hdr)
                  + (uint32_t)eh->n_records * sizeof(struct edit_rec);
    if (need > h->edits_sz) {
        uart_puts("[!] edits.bin truncated\r\n"); while (1) {}
    }
    const uint8_t *eb = (const uint8_t *)EDITS_SCRATCH_ADDR;
    uint32_t records_bytes = (uint32_t)eh->n_records
                           * (uint32_t)sizeof(struct edit_rec);
    uint32_t got_crc = crc32_two(eb + 4, 8,
                                 eb + sizeof(struct edits_hdr),
                                 records_bytes);
    if (got_crc != eh->crc32) {
        uart_puts("[!] edits.bin CRC FAIL computed=");
        uart_puthex32(got_crc); uart_puts(" expected=");
        uart_puthex32(eh->crc32); uart_puts("\r\n");
        while (1) {}
    }
    uart_puts("[rot] edits.bin CRC OK n_records=");
    uart_puthex32(eh->n_records); uart_puts("\r\n");

    /* === Step 4: pre-flight — symmetric-mask gate + pin-friendly gate.
     * Done BEFORE reading page-0 .rbf so we fail fast on bad records and
     * never half-write EPCS.  lut_apply_with_canon also re-checks
     * lc_init internally; the redundancy is intentional. */
    const struct edit_rec *recs =
        (const struct edit_rec *)((const uint8_t *)EDITS_SCRATCH_ADDR
                                  + sizeof(struct edits_hdr));
    for (uint32_t i = 0; i < eh->n_records; i++) {
        if (recs[i].mask != 0x0000u && recs[i].mask != 0xFFFFu) {
            uart_puts("[!] edit#"); uart_puthex32(i);
            uart_puts(" mask="); uart_puthex32(recs[i].mask);
            uart_puts(" rejected — mode H first-ship accepts only "
                      "symmetric masks {0x0000, 0xFFFF}\r\n");
            while (1) {}
        }
        lut_codec_t lc;
        lc_status_t st = lc_init(&lc, recs[i].x, recs[i].y, recs[i].n);
        if (st != LC_OK) {
            uart_puts("[!] edit#"); uart_puthex32(i);
            uart_puts(" (x="); uart_puthex32(recs[i].x);
            uart_puts(",y="); uart_puthex32(recs[i].y);
            uart_puts(",n="); uart_puthex32(recs[i].n);
            uart_puts(") rejected by lc_init status=");
            uart_puthex32((uint32_t)st); uart_puts("\r\n");
            while (1) {}
        }
    }
    uart_puts("[rot] pre-flight OK: ");
    uart_puthex32(eh->n_records);
    uart_puts(" records pass symmetric-mask + pin-friendly gates\r\n");

    /* === Step 5: read page-0 .rbf from EPCS into SDRAM. === */
    uint8_t *rbf = (uint8_t *)TPU_SCRATCH_ADDR;
    uart_puts("[rot] reading page-0 .rbf ("); uart_puthex32(MODE_H_RBF_BYTES);
    uart_puts(" B) from EPCS -> SDRAM @"); uart_puthex32(TPU_SCRATCH_ADDR);
    uart_puts("\r\n");
    epcs_fast_read(0u, MODE_H_RBF_BYTES, rbf);
    /* EPCS-native (bit-reversed of .rbf) -> .rbf form for the codec. */
    uart_puts("[rot] bit-reversing SDRAM buffer to .rbf form\r\n");
    mode_h_bitrev_buf(rbf, MODE_H_RBF_BYTES);

    /* === Step 6: σ⁻¹ XOR onto in-SDRAM .rbf + dirty-frame tracking. */
    static uint8_t dirty[CRC_DIRTY_BITMAP_BYTES];
    for (uint32_t i = 0; i < CRC_DIRTY_BITMAP_BYTES; i++) dirty[i] = 0;

    for (uint32_t i = 0; i < eh->n_records; i++) {
        lc_status_t st = lut_apply_with_canon(rbf,
                                              recs[i].x, recs[i].y, recs[i].n,
                                              recs[i].mask, dirty);
        if (st != LC_OK) {
            /* Should be unreachable — pre-flight already passed lc_init. */
            uart_puts("[!] edit#"); uart_puthex32(i);
            uart_puts(" lut_apply_with_canon FAIL status=");
            uart_puthex32((uint32_t)st); uart_puts("\r\n");
            while (1) {}
        }
    }
    uart_puts("[rot] σ⁻¹ XOR applied to "); uart_puthex32(eh->n_records);
    uart_puts(" record(s) in SDRAM\r\n");

    /* === Step 7: per-frame CRC-16 repair on touched frames only. */
    lc_patch_rbf_crc_frames(rbf, dirty);
    uart_puts("[rot] frame CRC-16 repair complete (dirty-frame walk)\r\n");

    /* === Step 8: SHA-256 of edited .rbf for the log (computed in .rbf
     * form so it matches host-side oracles from edit_rbf.py). === */
    uint32_t H_new[8];
    sha256_hw(rbf, MODE_H_RBF_BYTES, H_new);
    uart_puts("[rot] edited .rbf sha256=");
    for (int i = 0; i < 8; i++) uart_puthex32(H_new[i]);
    uart_puts("\r\n");

    /* Convert back to EPCS-native (bit-reversed) so the bytes we write
     * to slot 1 are what the configuration scanner expects on cold-boot.
     * From here on the SDRAM buffer is in EPCS-native form. */
    uart_puts("[rot] bit-reversing SDRAM buffer back to EPCS-native form\r\n");
    mode_h_bitrev_buf(rbf, MODE_H_RBF_BYTES);

    /* SHA of the EPCS-native bytes we'll write (= sha of `rbf` buffer
     * now that it's been bit-reversed back).  Used to compare against
     * slot-1 readback for idempotency + readback-verify. */
    uint32_t H_epcs[8];
    sha256_hw(rbf, MODE_H_RBF_BYTES, H_epcs);
    uart_puts("[rot] EPCS-native sha256 (for readback compare)=");
    for (int i = 0; i < 8; i++) uart_puthex32(H_epcs[i]);
    uart_puts("\r\n");

    /* === Step 9: idempotency — read slot 1, SHA-compare to H_epcs,
     * skip write if it's already byte-identical. */
    uint8_t *rb = (uint8_t *)EPCS_READBACK_ADDR;
    uint32_t H_slot1[8];
    uart_puts("[rot] reading EPCS slot 1 @"); uart_puthex32(EPCS_TPU_BASE);
    uart_puts(" for idempotency check\r\n");
    epcs_fast_read(EPCS_TPU_BASE, MODE_H_RBF_BYTES, rb);
    sha256_hw(rb, MODE_H_RBF_BYTES, H_slot1);
    uart_puts("[rot] slot 1 sha256=");
    for (int i = 0; i < 8; i++) uart_puthex32(H_slot1[i]);
    uart_puts("\r\n");
    int already = 1;
    for (int i = 0; i < 8; i++) if (H_slot1[i] != H_epcs[i]) { already = 0; break; }

    if (already) {
        uart_puts("[rot] slot 1 already byte-identical to edited .rbf "
                  "— skipping EPCS write (idempotent)\r\n");
    } else {
        /* === Step 10: epcs_write_image + readback SHA verify. === */
        uart_puts("[rot] writing edited .rbf to EPCS slot 1\r\n");
        int rc = epcs_write_image(EPCS_TPU_BASE, rbf, MODE_H_RBF_BYTES);
        if (rc != 0) {
            uart_puts("[!] epcs_write_image FAIL rc=");
            uart_puthex32((uint32_t)rc); uart_puts("\r\n");
            while (1) {}
        }
        epcs_fast_read(EPCS_TPU_BASE, MODE_H_RBF_BYTES, rb);
        sha256_hw(rb, MODE_H_RBF_BYTES, H_slot1);
        for (int i = 0; i < 8; i++) {
            if (H_slot1[i] != H_epcs[i]) {
                uart_puts("[!] readback SHA FAIL — slot 1 != intended "
                          "EPCS bytes at word "); uart_puthex32((uint32_t)i);
                uart_puts(" got="); uart_puthex32(H_slot1[i]);
                uart_puts(" exp="); uart_puthex32(H_epcs[i]);
                uart_puts("\r\n"); while (1) {}
            }
        }
        uart_puts("[rot] EPCS slot 1 readback SHA OK ("
                  "byte-identical to intended EPCS-form bytes)\r\n");
    }

    uart_puts("[rot] mode H complete — slot 1 staged with σ⁻¹ fabric edits.\r\n");
    uart_puts("[rot] user action required: openFPGALoader copy slot 1 "
              "(0x80000) -> slot 0 (0x00000), then power-cycle to load "
              "edited fabric.  Slot 0 unchanged until user promotes; "
              "safe to abort at this point with no fabric change.\r\n");
}

static void mode_compute(void)
{
    uart_puts("[stage2] Mode: TPU compute (Plan C-1 v3 — LUT-driven)\r\n");
    volatile uint32_t *tpu = (volatile uint32_t *)TPU_BASE;

    /* 1. Clear accumulators (CTRL[4]=1) */
    tpu[0] = 0x10u;
    uart_puts("[c] acc cleared\r\n");

    /* 2. Trigger LUT->PE auto-load (CTRL[8]=1) */
    tpu[0] = 0x100u;
    uart_puts("[c] LOAD_FROM_LUT triggered (CTRL[8]=1)\r\n");

    /* 3. Poll STATUS[1] (lut_load_busy) until clear */
    {
        uint32_t timeout = 100000u;
        while ((tpu[1] & 0x2u) && --timeout) { /* spin */ }
        if (timeout == 0u) {
            uart_puts("[!] LUT->PE load timeout — STATUS=");
            uart_puthex32(tpu[1]); uart_puts("\r\n");
            return;
        }
    }
    uart_puts("[c] PE weights loaded from LUT[0..15][23:16]\r\n");

    /* 4. Write X_IN = {x3=4, x2=3, x1=2, x0=1} */
    tpu[4] = 0x04030201u;
    uart_puts("[c] X_IN = 0x04030201 (x0=1, x1=2, x2=3, x3=4 as signed int8)\r\n");

    /* 5. Start compute (CTRL[0]=1) */
    tpu[0] = 0x1u;

    /* 6. Poll STATUS[0] (done) */
    {
        uint32_t timeout = 100000u;
        while (!(tpu[1] & 0x1u) && --timeout) { /* spin */ }
        if (timeout == 0u) {
            uart_puts("[!] compute timeout — STATUS=");
            uart_puthex32(tpu[1]); uart_puts("\r\n");
            return;
        }
    }
    uart_puts("[c] compute done\r\n");

    /* 7. Read results */
    for (int i = 0; i < 4; i++) {
        uart_puts("  RES[");
        uart_putc((char)('0' + i));
        uart_puts("] = ");
        uart_puthex32(tpu[8 + i]);
        uart_puts("\r\n");
    }
    uart_puts("[c] mode_c complete — results above are functions of the "
              "LUT contents loaded by the most recent mode_g.\r\n");
}

/* Mode 'l': Load Linux kernel + DTB + initramfs, boot directly */
static void mode_linux(void)
{
    uart_puts("[stage2] Mode: Linux direct boot\r\n");
    uart_puts("[stage2] Memory layout:\r\n");
    uart_puts("  Kernel:    "); uart_puthex32(KERNEL_LOAD_ADDR); uart_puts("\r\n");
    uart_puts("  DTB:       "); uart_puthex32(DTB_LOAD_ADDR); uart_puts("\r\n");
    uart_puts("  Initramfs: "); uart_puthex32(INITRD_LOAD_ADDR); uart_puts("\r\n");

    /* Step 1: Receive kernel */
    uint32_t kernel_size = xmodem_receive_verified(
        (uint8_t *)KERNEL_LOAD_ADDR, "kernel");
    if (kernel_size == 0) { while (1) {} }

    /* Step 2: Receive DTB */
    uint32_t dtb_size = xmodem_receive_verified(
        (uint8_t *)DTB_LOAD_ADDR, "DTB");
    if (dtb_size == 0) { while (1) {} }

    /* Step 3: Receive initramfs */
    uint32_t initrd_size = xmodem_receive_verified(
        (uint8_t *)INITRD_LOAD_ADDR, "initramfs");
    if (initrd_size == 0) { while (1) {} }

    /* Patch DTB chosen node with initrd-start/end
     * For simplicity, we don't patch the DTB here — the kernel
     * bootargs already has the earlycon and console settings.
     * initramfs is passed via a0/a1 convention or embedded.
     *
     * Actually, Linux needs initrd info in DTB chosen node.
     * We'll embed initramfs in kernel instead (CONFIG_INITRAMFS_SOURCE).
     * For now, just load all three and see what happens.
     */

    uart_puts("\r\n[stage2] All payloads loaded:\r\n");
    uart_puts("  Kernel:  "); uart_puthex32(kernel_size); uart_puts(" bytes\r\n");
    uart_puts("  DTB:     "); uart_puthex32(dtb_size); uart_puts(" bytes\r\n");
    uart_puts("  Initrd:  "); uart_puthex32(initrd_size); uart_puts(" bytes\r\n");

    uart_puts("\r\n[stage2] Kernel header:\r\n");
    dump_words(KERNEL_LOAD_ADDR, 8);

    uart_puts("[stage2] DTB header:\r\n");
    dump_words(DTB_LOAD_ADDR, 4);

    uart_puts("[stage2] Booting Linux...\r\n");
    uart_puts("  a0 = 0 (hartid)\r\n");
    uart_puts("  a1 = "); uart_puthex32(DTB_LOAD_ADDR); uart_puts(" (DTB)\r\n");
    uart_puts("  PC = "); uart_puthex32(KERNEL_LOAD_ADDR); uart_puts(" (kernel)\r\n");

    /* Write a small SDRAM test routine AFTER the kernel, to verify
     * code execution from SDRAM works before jumping to kernel.
     * Place it at kernel_end (rounded up to 4-byte boundary). */
    {
        uint32_t test_addr = (KERNEL_LOAD_ADDR + kernel_size + 3) & ~3;
        volatile uint32_t *code = (volatile uint32_t *)test_addr;

        uart_puts("[stage2] SDRAM exec test @");
        uart_puthex32(test_addr);
        uart_puts("\r\n");

        /* Write tiny RV32 program:
         *   lui t1, 0xFFF50      # t1 = 0xFFF50000 (UART base)
         *   li  t2, 'K'          # t2 = 0x4B
         *   sw  t2, 4(t1)        # write to DATA register
         *   ret                  # return to caller (ra) */
        code[0] = 0xFFF50337;    /* lui t1, 0xFFF50 */
        code[1] = 0x04B00393;    /* li  t2, 0x4B ('K') */
        code[2] = 0x00732223;    /* sw  t2, 4(t1) */
        code[3] = 0x00008067;    /* ret (jalr x0, ra, 0) */

        __asm__ volatile ("fence.i" ::: "memory");

        /* Call the test routine */
        void (*test_fn)(void) = (void (*)(void))test_addr;
        test_fn();

        /* If we see 'K', SDRAM code execution works */
        uart_puts(" ← SDRAM exec OK\r\n");

        /* Wait for TX to flush */
        volatile uint32_t *uart_ctrl = (volatile uint32_t *)0xFFF50000UL;
        while (!(uart_ctrl[0] & (1 << 18))) {}
    }

    __asm__ volatile ("fence.i" ::: "memory");

    /* Jump to kernel: a0=hartid(0), a1=DTB address */
    __asm__ volatile (
        "li a0, 0\n"
        "li a1, %0\n"
        "li t0, %1\n"
        "jr t0\n"
        :
        : "i"(DTB_LOAD_ADDR), "i"(KERNEL_LOAD_ADDR)
        : "a0", "a1", "t0"
    );

    __builtin_unreachable();
}

int main(void)
{
    neorv32_uart0_setup(UART_BAUD, 0);

    uart_puts("\r\n[stage2] ready - RV32IMAC NEORV32 loader\r\n");
    uart_puts("[stage2] CLK="); uart_puthex32(neorv32_sysinfo_get_clk());
    uart_puts("\r\n");

    /* Verify SDRAM works before anything */
    if (!sdram_test()) {
        uart_puts("[stage2] SDRAM FAIL - halting\r\n");
        while (1) {}
    }

    /* Wait for mode selection. BOOT_MODE_SELECT=2 build has no bootloader
     * ROM to fall back to, so we must NOT drop into mode_uboot on timeout.
     * Sit forever waiting for a host byte — same idle behavior as the
     * re-prompt loop. */
    uart_puts("[stage2] l=xmodem s=smoke d=dump w=wtest W=wmulti R=rdhdr B=baud b=bootSD t=tpuVerify g=genRbf P=epcsProbe Q=ruQuery X=paramRcfg r=reconfig\r\n");
    uart_puts("[stage2] CRTM locked — waiting for host command\r\n");
    int mode;
    while ((mode = uart_getc_timeout(3600000)) < 0) { }

    /* Non-terminal modes (R, W, s, w) return to the dispatcher so the
     * host can chain them in one session — sd_update.py relies on
     * R then W. Terminal modes (l, b, d, default=uboot) never return. */
    while (1) {
        if (mode == 'l') {
            mode_linux();              /* jumps to kernel, no return */
        } else if (mode == 'b') {
            mode_sd_boot();            /* jumps to kernel, no return */
        } else if (mode == 'd') {
            sd_dump();                 /* parametric: host sends lba+count */
        } else if (mode == 's') {
            sd_smoke();
        } else if (mode == 'w') {
            sd_write_test();
        } else if (mode == 'W') {
            sd_write_multi();
        } else if (mode == 'R') {
            sd_read_header();
        } else if (mode == 'B') {
            mode_set_baud();
        } else if (mode == 't') {
            mode_tpu_verify();         /* Phase 1: SD-side TPU SHA verify, halts */
        } else if (mode == 'g') {
            mode_generate();           /* Plan C-1 v2: SD→LUT loader (raw mask) */
        } else if (mode == 'G') {
            mode_generate_classic();   /* Plan C-1 v4: SD→LUT loader with σ⁻¹ math */
        } else if (mode == 'H') {
            mode_fabric_surgery();     /* Plan C-1 v5: SD→.rbf σ⁻¹ surgery→EPCS slot 1 */
        } else if (mode == 'c') {
            mode_compute();            /* Plan C-1 v3: LUT-driven TPU compute demo */
        } else if (mode == 'P') {
            mode_epcs_probe();         /* Phase 3: EPCS driver diagnostic */
        } else if (mode == 'r') {
            /* Phase 4: standalone remote-reconfig test (no SD needed). */
            uart_puts("[stage2] Mode: remote reconfig — boot from EPCS "
                      "page 0 (factory ALINX)\r\n");
            uart_puts("[rot] altremote: pgm_sel=0x000000 WD_EN=0 "
                      "AP_CONFIG_SEL=0 — triggering reconfig\r\n");
            int rr = epcs_remote_reconfig(0);
            /* Audit #9: success path never returns. */
            uart_puts("[rot] FALLBACK — page 0 reconfig failed (status=");
            uart_puthex32((uint32_t)rr); uart_puts(")\r\n");
        } else if (mode == 'X') {
            /* 2026-05-20 Path B: megafunction-based parametric reconfig.
             * Accepts 6 hex digits = 24-bit byte address; sets page +
             * WD-disable + Cd_early via megafunction param protocol then
             * fires reconfig.  Replaces the prior direct-primitive 29-bit
             * shift hex-payload interface. */
            uart_puts("[stage2] Mode: megafunction reconfig (Path B)\r\n");
            uart_puts("[host] send 6 hex digits for 24-bit byte address\r\n");
            uint32_t addr = 0;
            for (int i = 0; i < 6; i++) {
                int c = -1;
                while ((c = uart_getc_timeout(60000)) < 0) {}
                uint32_t nib;
                if      (c >= '0' && c <= '9') nib = c - '0';
                else if (c >= 'a' && c <= 'f') nib = c - 'a' + 10;
                else if (c >= 'A' && c <= 'F') nib = c - 'A' + 10;
                else { uart_puts("[!] bad hex — abort\r\n"); goto x_abort; }
                addr = (addr << 4) | nib;
            }
            addr &= 0x00FFFFFFu;
            uart_puts("[rot] target byte addr = "); uart_puthex32(addr); uart_puts("\r\n");
            uart_puts("[host] press 'y' to fire reconfig, any other char to abort\r\n");
            int fc;
            while ((fc = uart_getc_timeout(60000)) < 0) {}
            if (fc == 'y' || fc == 'Y') {
                int rr = epcs_remote_reconfig_ex(addr, 0u, 0u);
                uart_puts("[rot] FALLBACK/TIMEOUT — chip stayed alive (status=");
                uart_puthex32((uint32_t)rr); uart_puts(")\r\n");
            } else {
                uart_puts("[rot] aborted, no reconfig\r\n");
            }
        x_abort: ;
        } else if (mode == 'Q') {
            /* 2026-05-20 Path B: megafunction-based status read.  Reads
             * Reconfig-Source register via param=111 + read_source=01. */
            volatile uint32_t *altru_data   = (volatile uint32_t *)0xF3000000UL;
            volatile uint32_t *altru_ctrl   = (volatile uint32_t *)0xF3000004UL;
            volatile uint32_t *altru_status = (volatile uint32_t *)0xF3000008UL;
            uart_puts("[stage2] Mode: read reconfig source (Path B)\r\n");
            /* wait busy */
            for (volatile int i = 0; i < 100000 && ((*altru_status) & 0x1u); i++) {}
            *altru_ctrl = 0x7u | (1u << 4) | (1u << 8);  /* param=111, read_param=1, read_source=01 */
            /* wait busy clear */
            for (volatile int i = 0; i < 100000 && ((*altru_status) & 0x1u); i++) {}
            uint32_t src = (*altru_data) & 0x1Fu;
            uart_puts("[rot] reconfig source = "); uart_puthex32(src);
            switch (src) {
                case 0x10: uart_puts("  (nCONFIG external)\r\n"); break;
                case 0x08: uart_puts("  (CRC error)\r\n"); break;
                case 0x04: uart_puts("  (nSTATUS asserted)\r\n"); break;
                case 0x02: uart_puts("  (Watchdog timer)\r\n"); break;
                case 0x01: uart_puts("  (core nCONFIG / runtime)\r\n"); break;
                default:   uart_puts("  (unknown)\r\n"); break;
            }
        } else {
            uart_puts("[!] unknown mode byte — ignored\r\n");
        }
        /* Wait for next command. Long timeout so host has time. */
        uart_puts("[stage2] ready for next cmd\r\n");
        /* Persistent stage2: never give up on the host. Idle forever so a
         * later host run can reuse this stage2 with --persistent, avoiding
         * re-program + handshake + upload (~15-20 s). Board power-cycle or
         * a re-program by openFPGALoader is the only way out. */
        while ((mode = uart_getc_timeout(3600000)) < 0) { }
    }

    return 0;
}
