/*
    Copyright © 2019 Michal Schulz <michal.schulz@gmx.de>
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660 low-level support: the console core0 shares, the EABI divide helpers this core must
   carry (Cortex-A9 has no hardware divide) and the printing primitives.

   The console is the PS UART1 at 0xE0001000, the one xil_printf uses on core0: same DesignWare
   register set as the DE10-Nano's UART, 100 MHz input clock (xparameters: PS7_UART_1 clk),
   115200 8N1. Both cores print on it, so every message is wrapped in the uart_semaphore word of
   core0's SHARED struct (z3660_shared.h). */

#include <stdint.h>
#include <stdarg.h>

#include "support.h"
#include "z3660_memmap.h"
#include "z3660_shared.h"

#ifndef __aarch64__
asm(
"       .globl __aeabi_uidiv                \n"
"       .type __aeabi_uidiv,%function       \n"
"__aeabi_uidiv:                             \n"
"       push {%lr}                          \n"
"       sub %sp, %sp, #8                    \n"
"       push {%r0, %r1}                     \n"
"       pop  {%r1, %r2}                     \n"
"       mov %r0, %sp                        \n"
"       bl uidiv                            \n"
"       pop {%r0}                           \n"
"       add %sp, %sp, #4                    \n"
"       pop {%pc}                           \n"

"       .globl __aeabi_uidivmod             \n"
"       .type __aeabi_uidivmod,%function    \n"
"__aeabi_uidivmod:                          \n"
"       push {%lr}                          \n"
"       sub %sp, %sp, #8                    \n"
"       push {%r0, %r1}                     \n"
"       pop  {%r1, %r2}                     \n"
"       mov %r0, %sp                        \n"
"       bl uidiv                            \n"
"       pop {%r0}                           \n"
"       pop {%r1}                           \n"
"       pop {%pc}                           \n"

"       .globl __aeabi_idivmod             \n"
"       .type __aeabi_idivmod,%function    \n"
"__aeabi_idivmod:                          \n"
"       push {%lr}                         \n"
"       sub %sp, %sp, #8                   \n"
"       push {%r0, %r1}                    \n"
"       pop  {%r1, %r2}                    \n"
"       mov %r0, %sp                       \n"
"       bl sidiv_tail                      \n"
"       pop {%r0}                          \n"
"       pop {%r1}                          \n"
"       pop {%pc}                          \n"

"       .globl __aeabi_idiv                \n"
"       .type __aeabi_idiv,%function       \n"
"__aeabi_idiv:                             \n"
"       push {%lr}                         \n"
"       sub %sp, %sp, #8                   \n"
"       push {%r0, %r1}                    \n"
"       pop  {%r1, %r2}                    \n"
"       mov %r0, %sp                       \n"
"       bl sidiv_tail                      \n"
"       pop {%r0}                          \n"
"       add %sp, %sp, #4                   \n"
"       pop {%pc}                          \n"

"       .globl emu68_uldivmod_lepair       \n"
"       .type emu68_uldivmod_lepair,%function \n"
"emu68_uldivmod_lepair:                    \n"
"       push {%r4, %r5, %r6, %r7, %lr}    \n"
"       mov %r4, %r0                       \n"
"       mov %r5, %r1                       \n"
"       mov %r6, %r2                       \n"
"       mov %r7, %r3                       \n"
"       sub %sp, %sp, #16                  \n"
"       mov %r0, %sp                       \n"
"       mov %r2, %r5                       \n"
"       mov %r3, %r4                       \n"
"       push {%r6}                         \n"
"       push {%r7}                         \n"
"       bl uldiv                           \n"
"       add %sp, %sp, #8                   \n"
"       ldr %r0, [%sp, #4]                 \n"
"       ldr %r1, [%sp, #0]                 \n"
"       ldr %r2, [%sp, #12]                \n"
"       ldr %r3, [%sp, #8]                 \n"
"       add %sp, %sp, #16                  \n"
"       pop {%r4, %r5, %r6, %r7, %pc}     \n"

"       .globl emu68_ldivmod_lepair        \n"
"       .type emu68_ldivmod_lepair,%function \n"
"emu68_ldivmod_lepair:                     \n"
"       push {%r4, %r5, %r6, %r7, %lr}    \n"
"       mov %r4, %r0                       \n"
"       mov %r5, %r1                       \n"
"       mov %r6, %r2                       \n"
"       mov %r7, %r3                       \n"
"       sub %sp, %sp, #16                  \n"
"       mov %r0, %sp                       \n"
"       mov %r2, %r5                       \n"
"       mov %r3, %r4                       \n"
"       push {%r6}                         \n"
"       push {%r7}                         \n"
"       bl sldiv_tail                      \n"
"       add %sp, %sp, #8                   \n"
"       ldr %r0, [%sp, #4]                 \n"
"       ldr %r1, [%sp, #0]                 \n"
"       ldr %r2, [%sp, #12]                \n"
"       ldr %r3, [%sp, #8]                 \n"
"       add %sp, %sp, #16                  \n"
"       pop {%r4, %r5, %r6, %r7, %pc}     \n"
);
#endif

#define UART_BASE        ZYNQ_UART1_BASE      /* identity mapped: VA == physical */

/* The PS UART is NOT a 16550: it is a Cadence (xuartps_hw.h). The offsets are its own, and the
   character goes in the FIFO at 0x30, not in a "THR" at 0x00. Writing a character to 0x00 hits
   the CONTROL register: nothing comes out AND core0's console gets corrupted - which is what
   made this peripheral look dead from this core. Do not touch CR/MR/BAUDGEN from here either:
   core0's BSP configured them and it is printing through them. */
#define UART_CR         0x00                  /* control: DO NOT WRITE          */
#define UART_MR         0x04                  /* mode: DO NOT WRITE             */
#define UART_SR         0x2C                  /* channel status                 */
#define UART_FIFO       0x30                  /* TX/RX FIFO (write = TX)        */

#define SR_TFUL         (1u << 4)             /* TX FIFO full                   */
#define SR_TEMPTY       (1u << 3)             /* TX FIFO empty                  */

static int serial_up = 0;

static inline void wait_txready(void)
{
    uint32_t guard = 1000000u;
    /* TFUL clear = there is room in the TX FIFO. Bounded: a peripheral that never answers costs
       the guard, it does not hang the boot. */
    while ((rd32le(UART_BASE + UART_SR) & SR_TFUL) != 0u && --guard)
        ;
}

static inline void putByte(void *io_base, char chr)
{
    (void)io_base;
    if (!serial_up)
        return;

    /* Single byte store: the FIFO is a byte register, and a byte access does not depend on the
       core's endianness (this core runs BE8, the peripheral is little-endian). */
    if (chr == '\n') {
        wait_txready();
        *(volatile uint8_t *)(UART_BASE + UART_FIFO) = '\r';
    }
    wait_txready();
    *(volatile uint8_t *)(UART_BASE + UART_FIFO) = (uint8_t)chr;
}

void setup_serial(void)
{
    /* Core 0 owns this UART: its BSP configured it and it is printing through it right now. Do
       NOT reprogram it from here. Rewriting the divisor or resetting the TX FIFO (FCR_TX_RST)
       while core0 is mid-line kills *its* console - it ends up polling a status bit that never
       clears and the whole log stops mid-word. Measured on the board: the output ended at
       "core1 DDR marker (boot" exactly when this function ran.
       All this core needs is for the transmitter to be idle and the console marked as up. */

    /* Marker inside this function: it tells the two possible stalls apart. If the last breadcrumb
       core0 shows is B01E, the read below (the PS UART status register) never came back - the
       peripheral does not answer this core, and no software timeout can help, the AXI just waits.
       If it is B019, the console is up and the stall is later. */
    *(volatile uint32_t *)(Z3660_BOOT_MARKER_ADDR) = Z3660_BOOT_STEP_SERIAL;
    __asm__ volatile("dsb; mcr p15,0,%0,c7,c10,1; dsb" :: "r"(Z3660_BOOT_MARKER_ADDR));

    /* No poll of the PS UART here: measured on the board, a UART access from this core does not
       come back - the peripheral does not answer it and the AXI just waits, so no software timeout
       can save us. Core 0 has the console up already and the transmitter is idle by now; just give
       it a moment and mark the console as usable. If the first print turns out to stall as well,
       the fix is to carry the boot banner through the shared word core0 polls, not to touch this
       peripheral from here. */
    for (volatile uint32_t g = 0; g < 200000u; g++)
        ;

    serial_up = 1;
}

volatile unsigned char print_lock = 0;

void kprintf(const char * restrict format, ...)
{
    if (!serial_up) return;   /* no-op before the atomic spinlock when serial is off */
    va_list v;
    va_start(v, format);
    while (__atomic_test_and_set(&print_lock, __ATOMIC_ACQUIRE)) asm volatile("yield");
    sh_uart_take();
    vkprintf_pc(putByte, (void*)UART_BASE, format, v);
    sh_uart_give();
    __atomic_clear(&print_lock, __ATOMIC_RELEASE);
    va_end(v);
}

void vkprintf(const char * restrict format, va_list args)
{
    if (!serial_up) return;
    while (__atomic_test_and_set(&print_lock, __ATOMIC_ACQUIRE)) asm volatile("yield");
    sh_uart_take();
    vkprintf_pc(putByte, (void*)UART_BASE, format, args);
    sh_uart_give();
    __atomic_clear(&print_lock, __ATOMIC_RELEASE);
}
