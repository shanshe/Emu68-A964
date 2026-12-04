/*
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660: the m68k memory map, the DDR partition, the AXI window and the OCM pages, in one place.

   Everything here was read off the real Z3660 firmware (z3660_dev/Z3660/src/main.c) and off the
   working Core 1 emulator (z3660_dev/Z3660_emu/src/{main.h,cpu_emulator.cpp}); nothing is guessed.
   The guest regions are listed with the section number they occupy in the ARMv7 1 MB section
   table, because that table IS the guest's address space (the JIT runs with guest VA == m68k
   address; only the trapped sections take the data abort into the chipset backend, the ps_
   handlers in src/z3660/chipset_backend_z3660.c). */

#ifndef Z3660_MEMMAP_H
#define Z3660_MEMMAP_H

#include <stdint.h>

/* ---- Section attributes (ARMv7 short descriptor); the same encodings the rest of the tree
   uses in src/pistorm/amiga_memmap.h ---- */
#define MMU_CACHED      0x4c06   /* write-back, write-allocate, access for all */
#define MMU_CACHED_RO   0xcc06   /* ... the same, read-only (ROM staging)       */
#define MMU_FASTRAM     0x4c06
#define MMU_DEVICE      0x0c06   /* device / strongly ordered, uncached         */

/* Section attributes for the RTG zones, taken from Z3660_emu/src/defines.h - the very same policies
   core0 uses for its own table through rtg_cache_policy_core0():
     RTG_FB_CACHE_POLICY_FOR_EMU      0x16DEA  TEX=110 C=1 B=0 -> write-through, no write allocate
     RTG_SOFT3D_CACHE_POLICY_FOR_EMU  0x15DE6  -> write-back
     NORM_NONCACHE                    0x14DE2  TEX=100 C=0 B=0 -> non-cacheable
   All three carry bit 16 (S, shareable), and that is the part that matters here: both cores run
   with ACTLR.SMP set and core0 has the SCU and the PL310 up, so a shareable mapping is what makes
   this core's stores visible to core0 without any cache maintenance. Without S they live in this
   core's cache and core0 reads DDR (measured: an OP_SPRITE_BITMAP arriving with the previous op's
   geometry still in the shared struct).
   The domain field is the one thing that cannot be copied: this core programs DACR = 1, so only
   domain 0 is usable and the emulator's value (domain 15) would fault here. Same attributes,
   domain 0. */
#define MMU_RTG_FB      0x16c0a  /* write-through, shareable, domain 0          */
#define MMU_RTG_WB      0x15c06  /* write-back, shareable, domain 0             */
#define MMU_RTG_NC      0x14c02  /* non-cacheable, shareable, domain 0          */
#define MMU_TRAP        0x0000   /* translation fault -> data abort -> ps_*     */

/* ---- Guest (m68k) regions, as 1 MB section indices ---- */
#define SEC_CHIP_LO       0x000   /* $000000-$0FFFFF chip RAM (Agnus, on the A4000 board) */
#define SEC_CHIP_HI       0x001   /* $100000-$1FFFFF chip RAM                             */
#define SEC_Z2_LO         0x002   /* $200000-$9FFFFF Zorro II window, CIA, slow, custom   */
#define SEC_CIA_LO        0x00A
#define SEC_CIA           0x00B   /* $B00000-$BFFFFF CIA space (only $BFxxxx is decoded)  */
#define SEC_SLOW          0x00C
#define SEC_CUSTOM        0x00D   /* $D00000-$DFFFFF custom chips + RTC/IDE ($DFFxxx)     */
#define SEC_AUTOCONF      0x00E   /* $E00000-$EFFFFF extended ROM / autoconfig ($E80000)  */
#define SEC_ROM           0x00F   /* $F00000-$FFFFFF: ext ROM $F00000 + Kickstart $F80000 */
#define SEC_FASTRAM       0x080   /* $800000: the 128 MB the Z3660 serves from Zynq DDR    */
#define SEC_FASTRAM_TOP   0x100   /*   ($800000-$FFFFFF; the emulator maps it 1:1)         */
#define SEC_Z3_AUTOCONF   0xFF0   /* $FF000000: the Z3 autoconfig chain the guest reads    */

/* The ROMs live in Zynq DDR at the very address the FPGA also serves them from, so guest
   address == physical address for both halves and NO translation is needed:
   core0 sets shared->load_rom_addr = 0x00F80000 and shared->load_ext_rom_addr = 0x00F00000.
   One section covers both ($F00000-$FFFFFF), cached read-only. */
#define ROM_PHYS          0x00F80000u
#define EXTROM_PHYS       0x00F00000u

/* The Z3660's own RAM board (Zorro II "CPU RAM", 128 MB) and the optional 256 MB Z3 RAM board.
   Both are DDR: the FPGA serves the Amiga bus out of the same addresses, so the guest mapping
   is 1:1 for the Z2 window and 0x20000000-backed for the Z3 one (what cpu_emulator.cpp does
   with Z3660_Z3RAM_BASE). Which Z3 base the guest finally sees is decided by the SOFTWARE
   autoconfig (see below): first Z3 board gets $40000000, the next one $50000000. */
#define Z3RAM_DDR_BASE    0x20000000u
#define Z3RAM_SIZE_MB     256u
#define Z3RAM_M68K_BASE   0x40000000u   /* default; the autoconfig may move the boards around */
#define Z3RAM_M68K_ALT    0x50000000u

/* RTG (Zorro III). With autoconfig_rtg off it sits at $10000000; with the software autoconfig
   on it takes the first free Z3 slot. Its registers (< 0x2000 of the window) are NOT on the
   Amiga bus: core0 serves them through the SHARED handshake (write/read_rtg_register), the
   framebuffer and the Soft3D areas live in DDR at RTG_BASE+0x200000 (Z3660 memorymap.h). */
#define RTG_M68K_BASE_ALT 0x10000000u

/* The RTG's DDR block (Z3660 memorymap.h: RTG_BASE, with FRAMEBUFFER_ADDRESS = RTG_BASE + 0x200000).
   The guest's RTG window maps onto it from +0x200000 on; the first 2 MB are the registers, which
   are services and never memory. The SCSI board's boot-ROM area is read out of the same block
   (cpu_emulator.cpp reads it as Z3660_RTG_BASE + offset). */
#define RTG_DDR_BASE      0x18000000u
#define RTG_DDR_VA        0xA0000000u   /* port-only alias of RTG_DDR_BASE (0x180xxxxx is trapped) */

/* ---- The Z3660 AXI slave on GP1 (xparameters: Z3660_0 0x80000000..0x9FFFFFFF) ----
   REG0..REG8 at +0x00.. and the eight 64 MB quadrants:
     write 32/16/8 at +0x04000000 / +0x08000000 / +0x0C000000
     read  32/16/8 at +0x14000000 / +0x18000000 / +0x1C000000
   with the offset ((addr & 0x00FFFFFF) << 2), the bank in REG6 and the ack in REG5. */
/* Breadcrumb channel for the bring-up: core1 writes a step word here and core0 reads it back
   (byte-swapped) in its boot diagnostics. Every write must be cleaned by MVA afterwards, or the
   value stays dirty in core1's L1 and core0 keeps seeing the previous step. */
#define Z3660_BOOT_MARKER_ADDR   (CORE1_LOAD_BASE + 0x00600008u)   /* inside our window */
#define Z3660_BOOT_STEP_SERIAL   0xB007B01Eu   /* inside setup_serial() */

#define Z3660_AXI_BASE    0x80000000u
#define Z3660_AXI_SPAN    0x20000000u

/* ---- Core 1 itself ----
   Loaded at 0x31000000 - the FSBL copies it there from the BOOT.BIN partition
   ([load=0x31000000]Emu68.img) and core0 hands the address to core1 through the OCM word
   0xFFFFFFF0 - but linked at the 0xff800000 shadow, as the
   DE10-Nano port does: the bootstrap (src/armhf/start.c, the DE10NANO branch) maps both the low
   identity window and the 0xff8+ shadow, and the firmware stays clear of every guest address.
   Z3660_emu's own firmware keeps 0x30000000-0x30800000, so the two Core 1 images live side by
   side in the BOOT.BIN and core0 picks the entry point by boot mode. */
/* The FSBL parks this image at 0x31000000, which is storage, not where it runs: Core 0 copies it
   to 0x30000000 - the only entry the boot path accepts - just before releasing Core 1, and only
   in EMU68 mode. In the EMU modes Core 1 starts Z3660_emu at that same address instead. So this
   image always runs from 0x30000000, exactly as it did before, and no handover is involved. */
#define CORE1_LOAD_BASE   0x30000000u
#define CORE1_LINK_BASE   0xff800000u
#define CORE1_WINDOW_MB   8u

/* Free DDR above both Core 1 images for the JIT pool (Core 1 owns 0x30000000-0x3FFFFFFF; core0
   keeps 0x01000000-0x30000000: its own image and heap, the guest RAM/RTG/Z3 backing windows).
   This firmware's window ends 8 MB above its load address (0x31800000) and Z3660_emu's image
   ends well below that, so the pool runs 0x32000000-0x36000000 (JITPOOL_SIZE_MB = 64). */
#define JITPOOL_DDR_BASE  (CORE1_LOAD_BASE + 0x00800000u)   /* right above our 8 MB window */
#ifndef JITPOOL_SIZE_MB
#define JITPOOL_SIZE_MB   64u
#endif
#if (JITPOOL_DDR_BASE + ((JITPOOL_SIZE_MB) * 1024u * 1024u)) > 0x40000000u
#error "the JIT pool runs past the end of DDR"
#endif

/* ---- OCM (0xFFFF0000, 256 KB) ----
   core0 keeps its SHARED struct at the very bottom of it (Z3660_emu/src/main.h) and our stack
   sits above it. The firmware cannot address 0xFFFF0000 as itself (that VA is part of the
   0xff800000 shadow), so the OCM is aliased at a free VA: SHARED_VA is the SHARED struct as Core
   1 sees it, CORE1_SCRATCH_VA a private slot well above core0's 256 bytes. */
#define OCM_PHYS          0xFFFF0000u
#define OCM_SIZE          0x00040000u
/* The OCM is 256 KB at 0xFFFC0000 (its top 64 KB is mirrored at 0xFFFF0000 - that mirror is where
   core0 keeps the SHARED struct and the CPU1 start address, UG585). Core 1 reaches it through the
   1 MB section at index 0xC00, which maps physical 0xFFF00000, so the VA is that section's base
   plus the mirror's offset *inside the section* (0xFFFF0000 - 0xFFF00000 = 0xF0000). This was wrong
   twice before (0xC0000000 and 0xC0030000): every handshake word then landed somewhere core0 never
   looks, which is why the boot ack and the progress markers were invisible for a whole day. */
#define OCM_FW_VA         0xC00F0000u
#define SHARED_VA         (OCM_FW_VA)
#define SHARED_PTR        ((volatile uint32_t *)(SHARED_VA))
#define CORE1_SCRATCH_VA  (OCM_FW_VA + 0x0000E000u)   /* core0 uses the first 256 bytes only */

/* Trace channel for the bring-up, in the OCM and NOT in DDR. Measured on the board: the OCM word
   (CORE1_SCRATCH_VA, written by bootprog) updates on every run, while the DDR step word at
   0x30700008 is the one that stops advancing. The ARM's DDR window (0x30000000 + 0x0FF00000 per
   Z3660_emu/lscript.ld) is far larger than this firmware needs, which is what you would expect of
   guest memory the FPGA arbitrates - so a write there can wait for the arbiter. The OCM is this
   core's own and has never failed. */
#define CORE1_TRACE_VA    (OCM_FW_VA + 0x0000F000u)   /* 0xFFFFF000, inside the 64 KB shared slot */

/* ---- PS peripherals we touch (identity mapped, so VA == physical) ---- */
#define ZYNQ_UART1_BASE   0xE0001000u   /* the console core0 prints on (xil_printf, 115200) */
#define ZYNQ_GPIO_BASE    0xE000A000u   /* IPL MIO 0/9/12, reset MIO 10, bus request MIO 8 */
#define ZYNQ_SCU_PHYS     0xF8F00000u
#define ZYNQ_L2C310_PHYS  0xF8F02000u   /* core0's BSP already enabled it: we inherit it  */
#define ZYNQ_SLCR_PHYS    0xF8000000u

/* ---- The PL video formatter, reachable from this core ----
   Z3660_emu answers the RTG register 0x17C (VBLANK status) straight from here instead of going
   through core0 (uae_emulator.cpp:471-477), and that is what makes a double-buffered demo's
   VBLANK polling free. A guest poll of that register through the mailbox costs ~143 us measured,
   so it paces the whole demo. Private VA alias: 0xFB...... is never a guest Z3 address. */
#define ZYNQ_VIDEO_FMT_PHYS   0x7FC00000u   /* 1 MB section base; the formatter sits at +0x20000 */
#define Z3660_VIDEO_FMT_VA    0xFB000000u   /* private alias, mapped device below               */
#define Z3660_VIDEO_FMT_PTR   (Z3660_VIDEO_FMT_VA + 0x00020000u)

/* ---- Reset vector ----
   Where the m68k starts after a reset: the ROM's first two longs. The guest reads them through
   section $F (1:1 to DDR). Kept as a helper because the overlay may move the ROM to $0. */
#define ROM_RESET_VECTOR  (0x00F80000u)

/* ---- The bits the shared data-abort handler needs (src/armhf/vectors.c) ----
   On the DE10-Nano the handler asks amiga_memmap.h's curated decoder list whether a faulting
   access belongs to the chipset or is simply not decoded. Here the section map already IS that
   list: every section left as a trap is served by the Amiga bus through the ps_ functions, so the
   answer is a lookup in the very table the fault came from. */
extern uint32_t mmu_table[4096];

static inline int amiga_is_seam_addr(unsigned int addr)
{
    uint32_t d = mmu_table[addr >> 20];

    /* A fault, OR a coarse second-level table. The RTG's register megabyte is now a page table
       whose first 128 pages are left as faults (registers, and the ROM above them, are services),
       and a second-level translation fault must reach the router exactly like a trapped section.
       Comparing with MMU_TRAP alone sent those faults down the open-bus path - reads all ones,
       writes vanish - and the board stopped answering: the Kickstart no longer even read the
       DiagArea. Section descriptors end in 0b10, so they cannot match here. */
    return d == MMU_TRAP || (d & 0x3u) == 0x1u;
}

/* The "shared folder" doorbell of the MiSTer port (EMU68_SHARE_L2 / EMU68_SHARE_DOORBELL) does not
   exist on this board: an empty window, exactly like the DE10-Nano's non-AXI builds. */
extern volatile unsigned int emu68_health_scratch[0x1800];
#define SHARE_M68K_BASE   0x00DD4000u
#define SHARE_M68K_TOP    0x00DD4000u
#define SHARE_FW_PTR      ((void *)emu68_health_scratch)

/* ---- The descriptor page Core 1 reads its run-time settings from ----
   Not a piece of hardware: a wire protocol between core0 and this firmware, whose layout lives in
   the DE10-Nano's amiga_memmap.h inside the CHIPSET_AXI block. The Z3660 will publish its own copy
   from core0 (ZTop), so the block is repeated here rather than included from there (that one also
   carries the DE10's DDR carve-out, which is not ours). Keep the two in step until the port has a
   core0 that writes this page; until then the magic check below simply fails and every lever
   keeps its build-time default. */
#define FEAT_DESC_OFFSET  0x5100u
#define FEAT_DESC_MAGIC   0x46545231u   /* 'FTR1' */
#define FEAT2_OFFSET      (FEAT_DESC_OFFSET + 8u)
#define FEAT2_LCNT_SHIFT  0
#define FEAT2_LCNT_MASK   0x0000000Fu
#define FEAT2_NO_BACKEDGE     0x00000010u
#define FEAT2_NO_OMMX_BANKS   0x00000020u
#define FEAT2_BLTPACE_SHIFT   8
#define FEAT2_BLTPACE_MASK    0x0000FF00u
#define FEAT2_BLTPACE_TUNED   0u
#define FEAT2_BLTPACE_OFF     255u
#define FEAT2_BLTPACE_UNIT_NS 100u
#define FEAT2_DTREE_ON        0x00010000u
#define FEAT2_A3D_WAIT_EXACT  0x00020000u
/* The guest's 68040 / 68060 MMU on this core's own MMU. Same bit as the DE10's amiga_memmap.h:
   the emulator's wire format is one, whatever the board. Kept in step until core0 learns to
   publish the page; until then z3660_guest_mmu (start_z3660.c) supplies the answer. */
#define FEAT2_GUEST_MMU       0x00080000u

#define FEAT_OMMX_DECODE  0x00000001u
#define FEAT_OMMX_ANNOUNCE 0x00000002u
#define FEAT_FPU_OFF       0x00000004u
#define FEAT_CPU_68040     0x00000008u
#define FEAT_CPU_68060     0x00008000u
#define FEAT_RTG_OFF       0x00000010u
#define FEAT_AHI_OFF       0x00000020u
#define FEAT_JITSTATS_OFF  0x00000040u
#define FEAT_CHIP_COMPAT   0x00000080u
#define FEAT_JIT_DEPTH_SHIFT  8
#define FEAT_JIT_DEPTH_MASK   0x00000F00u
#define FEAT_IPL_POLL_SHIFT   12
#define FEAT_IPL_POLL_MASK    0x00007000u
#define FEAT_DBF_SLOWDOWN     0x00010000u
#define FEAT_CHIP_SLOW_SHIFT  17
#define FEAT_CHIP_SLOW_MASK   0x001E0000u
#define FEAT_BLITWAIT         0x00200000u
#define FEAT_BLITWAIT_RSVD    FEAT_BLITWAIT
#define FEAT_CCR_SCAN_SHIFT   22
#define FEAT_CCR_SCAN_MASK    0x01C00000u
#define FEAT_CACR_POLICY_SHIFT    25
#define FEAT_CACR_POLICY_MASK     0x06000000u
#define FEAT_NOCACHE_DEPTH_SHIFT  27
#define FEAT_NOCACHE_DEPTH_MASK   0x78000000u
#define FEAT_FP_RESIDENT_OFF      0x80000000u

#define LIVE_REQ_OFFSET   0x5140u
#define LIVE_ACK_OFFSET   0x5144u
#define LIVE_RB_OFFSET    0x5180u
#define LIVE_REQ_MAGIC    0x4C56u        /* 'LV'  */
#define LIVE_ACK_MAGIC    0x4C41u        /* 'LA'  */
#define LIVE_RB_MAGIC     0x4C565231u    /* 'LVR1' */

/* Where that page lives. CORE1 RAM - the ARM's own private DDR, inside the 8 MB window the section
   map already covers, in its own uncached megabyte (the same treatment the boot marker gets).

   It used to sit at CORE1_SCRATCH_VA + 0x5180, which is past the end of the 64 KB OCM alias: every
   access to it left the mapped range, went out over the Amiga bus (where nothing decodes it) and
   came back as a bus error. Because the exception telemetry writes here from the data abort
   handler, each fault produced another fault - a feedback loop with no exit that hung the port.
   Real DDR cannot do that: it is always mapped and always answers.

   Whoever wants to read the mirror points at this address. */
#define LAUNCH_HEALTH_MIRROR_VA  (CORE1_LOAD_BASE + 0x00700000u)

/* Guest MMU counters, in the same uncached mirror megabyte as the feature page (src/armhf/guest_mmu.c
   gmmu_publish). Not in the health block proper: it is 88 bytes at a fixed, round offset, and the
   health ring's layout is already published. Same offsets and magic as the DE10's amiga_memmap.h. */
#define GMMU_STATS_OFFSET        0x5FA0u
#define GMMU_STATS_MAGIC         0x474D5531u   /* 'GMU1' */

/* 68k exception log: {format<<12|vector, m68k PC, SR}, written by EVERY exception the JIT emits
   (src/M68k_Exception.c, which spells the same address out because it cannot include this header)
   and polled by the dispatch loop in start_z3660.c. It has to be written from inside the emitted
   code: the frame is gone by the time anything outside can look at it. Sits in the same uncached
   megabyte as the boot breadcrumbs, so a plain store lands in DDR with no cache maintenance. */
#define Z3660_EXC_LOG_VA         Z3660_DIAG_RESERVE_VA   /* the emitted log and the poll share it */

/* ---- Diagnostics mailbox: one 4 KB page of core 1's own DDR, reserved here ---------------------
   Why a fixed reservation and not malloc(): the writers are (a) code the JIT EMITS, which can only
   carry the address as a compile-time constant, and (b) m68k_do_rte, which runs between guest
   frames where touching a TLSF pool (cacheable, shared state) is the last thing wanted. It is also
   read by core 0 / the boot summary across a reset, so the reader cannot learn a pointer that only
   exists in the writer's heap. Hence: a fixed page, in the region this map already covers, mapped
   DEVICE by the same loop that maps the boot marker and the mirror - a plain store from emitted
   code reaches DDR with no cache maintenance (a clean was measured fatal here, see above).

   Placement check, so nobody moves it onto something live: CORE1_LOAD_BASE + 0x00000000..0x00260000
   is the image, +0x00500000..0x00700000 the local TLSF heap (start_z3660.c), +0x00600008 the boot
   marker, +0x00700000..+0x007FFFFF the health mirror, +0x00800000 the JIT pool. 0x00400000 sits
   between the image and the heap in the same cached-then-overridden scheme; the #if below keeps it
   clear of both ends. */
/* Where it lives, and why up there: DDR for core 1 is 0x30000000-0x3FFFFFFF, not just the 8 MB the
   bootstrap maps a section table for - the JIT pool already lives at 0x32000000-0x36000000 for the
   same reason. Everything below 0x30800000 is spoken for (image up to _end = +0x25B000, the local
   heap at 0x30500000-0x30700000, the boot breadcrumb and the health mirror at 0x3060_0008 /
   0x3070_0000), and the two attempts to squeeze this page in between them failed for a reason worth
   keeping: the first landed on memory tlsf hands out (ICache array, temporary code) and the second
   was not 1 MB aligned, so the section descriptor pointed 512 KB away from the address being read
   and the record was read back as garbage. 0x3F000000 is free, far from everything, and is a section
   base, so the descriptor and the index can never disagree. */
#define Z3660_DIAG_RESERVE_VA    (CORE1_LOAD_BASE + 0x0F000000u)   /* 0x3F000000, 4 KB */
#define Z3660_DIAG_RESERVE_LEN   0x00001000u

/* 1 MB alignment is not a style rule: mmu_table[] is indexed by section, so an unaligned base makes
   the descriptor point at the start of the megabyte and every access land somewhere else. */
#if (Z3660_DIAG_RESERVE_VA & 0x000FFFFFu)
#error "diagnostics page must be 1 MB aligned (it is mapped by section)"
#endif
#if (Z3660_DIAG_RESERVE_VA < CORE1_LOAD_BASE + 0x0F000000u) || (Z3660_DIAG_RESERVE_VA >= 0x40000000u)
#error "diagnostics page must live in core 1's own DDR, above everything else it uses"
#endif
#if (Z3660_DIAG_RESERVE_VA >= (JITPOOL_DDR_BASE - 0x00100000u)) && \
    (Z3660_DIAG_RESERVE_VA < (JITPOOL_DDR_BASE + (JITPOOL_SIZE_MB * 1024u * 1024u)))
#error "diagnostics page lands inside the JIT pool"
#endif

/* Layout of that page. Both writers below hand each other words, so the fields are fixed and
   word-sized; a reader takes [0] first and only trusts the rest when the magic matches.

     +0x000  DIAG_MAGIC_EXC, then  {format<<12|vector, m68k PC, SR, sequence}
     +0x100  DIAG_MAGIC_RTE, then  {fmt<<16|words, SR, PC, SP, words at SP...}
     +0x400  DIAG_MAGIC_BERR, then {A1+0, A1+0x40000, A3+0, A6+0, sequence}   (set by core1's
             bus-error report when Z3660_BERR_DUMP is built in)                          */
#define Z3660_DIAG_MAGIC_EXC     0x45584331u   /* "EXC1" */
#define Z3660_DIAG_MAGIC_RTE     0x52544531u   /* "RTE1" */
#define Z3660_DIAG_MAGIC_BERR    0x42455231u   /* "BER1" */

#endif /* Z3660_MEMMAP_H */
