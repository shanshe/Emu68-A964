/*
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660: the pages Core 1 shares with core0, as Core 1 sees them.

   Core 0 lives in z3660_dev/Z3660/src/main.h (struct SHARED at 0xFFFF0000). The OCM is aliased at
   OCM_FW_VA (z3660_memmap.h) because 0xFFFF0000 itself belongs to the firmware's own shadow. The
   offsets below are that struct's, verbatim.

   ENDIANNESS: core0 is little-endian and this core runs BE8, so a plain word load of an OCM field
   written by core0 comes out byte-swapped. Everything crossing the OCM goes through sh_read() /
   sh_write(), which convert. A value handed to the m68k (RTG/SCSI data) is NOT converted: the m68k
   is big-endian, which is what we are. */

#ifndef Z3660_SHARED_H
#define Z3660_SHARED_H

#include <stdint.h>
#include "support.h"
#include "z3660_memmap.h"

/* ---- the handshake words Core 1 uses (offsets from struct SHARED in Z3660_emu/src/main.h) ---- */
#define SH_shared_data        0x000u   /* "core1 is up" / per-message flag            */
#define SH_write_rtg          0x004u
#define SH_write_rtg_addr     0x008u
#define SH_write_rtg_data     0x00Cu
#define SH_core0_hold         0x010u   /* ask core0 to stand back before touching the MMU */
#define SH_core0_hold_ack     0x014u
#define SH_irq                0x018u
#define SH_uart_semaphore     0x01Cu   /* serialises the console between the two cores    */
#define SH_jit_enabled        0x020u
#define SH_reset_emulator     0x024u
#define SH_load_rom_emu       0x028u
#define SH_load_rom_addr      0x02Cu
#define SH_int_available      0x030u
#define SH_cfg_emu            0x034u   /* which engine core0 asked for (enum BOOTMODE)     */
#define SH_write_scsi         0x038u
#define SH_write_scsi_addr    0x03Cu
#define SH_write_scsi_data    0x040u
#define SH_write_scsi_type    0x044u
#define SH_read_scsi          0x048u
#define SH_read_scsi_addr     0x04Cu
#define SH_read_scsi_data     0x050u
#define SH_read_scsi_type     0x054u
#define SH_scsiboot_rom_loaded 0x058u
#define SH_read_rtg           0x060u
#define SH_read_rtg_addr      0x064u
#define SH_read_rtg_data      0x068u
#define SH_mmu_core1_add      0x06Cu
#define SH_z3_enabled         0x070u
#define SH_load_ext_rom_addr  0x074u
#define SH_load_romext_emu    0x078u
#define SH_nops_write         0x07Cu   /* bus pacing: extra loops per guest write          */
#define SH_nops_read          0x080u
#define SH_z2_enabled         0x090u
#define SH_arm_freq_code      0x098u
#define SH_write_floppy       0x09Cu
#define SH_write_floppy_addr  0x0A0u
#define SH_write_floppy_data  0x0A4u
#define SH_write_floppy_type  0x0A8u
#define SH_read_floppy        0x0ACu
#define SH_read_floppy_addr   0x0B0u
#define SH_read_floppy_data   0x0B4u
#define SH_read_floppy_type   0x0B8u
#define SH_debug_scsi         0x0BCu
#define SH_kbd_seq            0x0C0u   /* CIA-A keyboard as the ADF menu watches it         */
#define SH_kbd_raw            0x0C4u
#define SH_kbd_reg            0x0C8u
#define SH_kbd_wr             0x0CCu
#define SH_kbd_rd             0x0D0u
#define SH_kbd_fifo           0x0D4u   /* 16 words, ends at 0x114                           */

/* ---- OCM access, little-endian fields (see the note above) ---- */
static inline uint32_t sh_read(unsigned off)
{
    return LE32(*(volatile uint32_t *)(SHARED_VA + off));
}

static inline void sh_write(unsigned off, uint32_t value)
{
    *(volatile uint32_t *)(SHARED_VA + off) = LE32(value);
}

static inline uint32_t sh_read_set(unsigned off, uint32_t value)
{
    uint32_t old = sh_read(off);
    sh_write(off, value);
    return old;
}

/* The console: core0 prints through the same UART, and both sides serialise on this word. */
static inline int sh_uart_take(void)
{
    for (uint32_t guard = 2000000u; guard; guard--) {
        if (sh_read(SH_uart_semaphore) == 0u) {
            sh_write(SH_uart_semaphore, 1u);
            return 1;
        }
    }
    return 0;   /* core0 is holding it: print anyway rather than hang the bring-up */
}

static inline void sh_uart_give(void)
{
    sh_write(SH_uart_semaphore, 0u);
}

/* "stand back, I am about to touch the MMU/TLB" - the L2 is shared and core0 must not be running
   while a section is rewritten (the classic hang of these remaps). Returns 1 when core0
   acknowledged the hold, 0 when it did not answer in time: worth reporting, because it says
   whether core0 is still alive and serving at all. */
static inline int z3660_core0_hold(void)
{
    sh_write(SH_core0_hold, 1u);
    /* core0 only ever looks at this word after shared_data wakes it up (cpu_emulator.c,
       emulator_thread: PT_WAIT_UNTIL(shared_data==1) and then the if/else chain), so raising the
       request on its own leaves it unserved - and then the section rewrite below runs with core0
       live on the SHARED PL310, which is the classic way to hang these remaps. The reference
       (Z3660_emu/src/cpu_emulator.cpp) sets both words for exactly this reason. */
    sh_write(SH_shared_data, 1u);
    for (uint32_t guard = 2000000u; guard; guard--) {
        if (sh_read(SH_core0_hold_ack) != 0u)
            return 1;
    }
    return 0;
}

static inline void z3660_core0_release(void)
{
    sh_write(SH_core0_hold, 0u);
}

#endif /* Z3660_SHARED_H */
