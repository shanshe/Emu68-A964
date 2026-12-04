/*
    Copyright © 2019 Michal Schulz <michal.schulz@gmx.de>
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660 (Zynq-7020, Cortex-A9) start-up and the m68k dispatch loop on core #1.

   Sibling of src/de10nano/start_de10nano.c: the CPU side (JIT, armhf back-end, m68k model, the
   dispatch loop) is the same and is not touched here, what differs is the platform - the
   Zynq-7000 peripherals, the guest map of the Z3660 (1:1 ROM and RAM out of Zynq DDR, traps for
   everything the A4000 board answers) and the transport to the real Amiga bus
   (src/z3660/chipset_backend_z3660.c). There is no chipset in the FPGA on this board and no board
   model on this side either: the Z3660's own boards (RTG, SCSI, floppy, audio, Ethernet) are
   core0's, reached through the SHARED handshake.

   Core 0 (z3660_dev/Z3660/src/main.c) loads this image at CORE1_LOAD_BASE, writes that address to
   the OCM word 0xFFFFFFF0, raises the event and sets shared_data; this core acknowledges by
   clearing shared_data. Nothing else is needed to start: the Kickstart is already in DDR at
   0x00F80000 (and the extended ROM at 0x00F00000) before the kick, so the m68k's reset vector is
   read straight out of it.

   STATE: platform, map and runtime loop are ported. The Amiga-bus transport (the ps_read_ and
   ps_write_ families in src/z3660/chipset_backend_z3660.c) and the software autoconfig of the
   Z3660's boards are not, so a guest still cannot boot with this image. See
   z3660_dev/.hermes/plans/ for the phases. */

#include <stdarg.h>
#include <stdint.h>

#include "config.h"
#include "support.h"
#include "tlsf.h"
#include "M68k.h"
#include "lists.h"
#include "EmuFeatures.h"
#include "jit_levers.h"
#include "guest_mmu.h"     /* inert unless EMU68_GUEST_MMU; the boot line and the heartbeat need its struct */
#include "OMMX.h"
#include "z3660_memmap.h"
#include "z3660_shared.h"

void _start();

extern const struct BuildID g_note_build_id;

extern int __bootstrap_end;
extern void * tmp_stack_ptr;

extern void init_vectors(void);
extern void setup_serial(void);   /* support_z3660.c: marks the console usable (no reg writes) */
extern void ps_setup_protocol(void);
extern void ps_pulse_reset(void);
extern void ps_enable_arm_bus(void);
extern int  chipset_alive(void);
extern int  chipset_pending_ipl(void);
extern void chipset_ack_ipl(int level);
extern int  chipset_seam_in_reset(void);
extern void z3660_boards_reset(void);
extern void z3660_boards_init(void);

void start_emu(void *);

/* The translator's step-trace helper (the DE10-Nano defines it in its own start file; every
   platform that runs the runtime loop must provide it). */
uint32_t last_PC = 0xffffffff;

/* Per-block pace of the interpreter-style translation, off by default (EMU68_BLOCKSPIN is not
   defined for this target, so this is 0 and the fast dispatcher is allowed to chain units). */
#ifndef EMU68_BLOCKSPIN
#define EMU68_BLOCKSPIN 0
#endif
volatile uint32_t g_block_spin = (EMU68_BLOCKSPIN);

int g_blitter_busy = 0;

/* The m68k's reset vector, taken from the ROM core0 left in DDR (it is what the real A4000 CPU
   reads at power-on). Filled in boot() and re-read on every re-boot. */
static uint32_t g_rom_ssp, g_rom_pc;

/* Fallback when the ROM is not there: the top of the guest RAM window the Z3660 serves from DDR
   (0x08000000-0x0FFFFFFF), where a 128 MB machine's ROM SSP points too. */
#define M68K_BOOT_SSP_DEFAULT  0x0FFFFFFCu

static uint32_t g_last_rom_hash = 0;

#if EMU68_HOST_BIG_ENDIAN
static const char bootstrapName[] = "Emu68-A9 runtime/ARM v7-a BigEndian (Z3660)";
#else
static const char bootstrapName[] = "Emu68-A9 runtime/ARM v7-a LittleEndian (Z3660)";
#endif

/* Where the boot progress words go: the OCM aliased at OCM_FW_VA, well above the 256 bytes core0
   keeps for its own struct (0xFFFF0000 is *its* SHARED; on the DE10-Nano the same word is a
   scratch page, here it is not). */
static void bootprog(uint32_t v)
{
    /* Same mechanism as BOOT_STEP, which is proven on this board: store, clean that one line by
       MVA with DCCMVAC, dsb. The arm_flush_cache() call that used to live here is the only code
       between the B020 breadcrumb (seen on every run) and the B021 one (never seen): its length-4
       form ends up issuing a cache maintenance op on the OCM scratch address, i.e. on memory that
       is not cacheable, which ARMv7 leaves unpredictable. */
    volatile uint32_t *p = (volatile uint32_t *)(uintptr_t)CORE1_SCRATCH_VA;

    *p = v;                              /* the OCM is not cacheable: no maintenance needed */
    asm volatile("dsb" ::: "memory");
}

void printf(const char * restrict format, ...)
{
    va_list v;
    va_start(v, format);
    vkprintf(format, v);
    va_end(v);
}

/* ---- 1 MB section map ----

   The section table *is* the guest's address space: the JIT runs m68k code with the guest
   address as the VA, so every region the emulated CPU can touch must be mapped here, either to
   DDR (RAM) or as a trap that lands in the data abort handler, which forwards the cycle to the
   chipset backend (ps_read_*, ps_write_*).

   Sections 0xff8..0xfff are LEFT ALONE: they are the firmware's own shadow mapping, patched by
   the bootstrap in src/armhf/start.c (the DE10NANO branch) so that VA 0xff800000 -> phys
   CORE1_LOAD_BASE (0x31000000, where the FSBL put this image). Wiping them would pull the rug
   out from under this very function. */
static void z3660_build_section_map(void)
{
    unsigned s;

    /* Guest chip RAM and everything the A4000 board answers: chip RAM ($0-$1FFFFF), the Zorro II
       window ($200000-$9FFFFF), CIA/slow/custom and the autoconfig space. All trapped. */
    for (s = 0x000; s <= SEC_AUTOCONF; s++)
        mmu_table[s] = MMU_TRAP;

    /* ROM: $F00000-$FFFFFF is the extended ROM followed by the Kickstart, both already in DDR at
       exactly those addresses (core0 loaded them there), so guest address == physical address.
       One section covers both halves; cached read-only. */
    mmu_table[SEC_ROM] = EXTROM_PHYS | MMU_CACHED_RO;

    /* Zorro III space ($10000000-$7FFFFFFF): trapped for now. The software autoconfig (the
       Z3660's Z2/Z3 boards are configured by the CPU side, not by the FPGA - the FPGA only does
       that when a real CPU is in charge) rewrites the RTG and Z3 RAM windows at boot. */
    for (s = 0x010; s <= 0x07F; s++)
        mmu_table[s] = MMU_TRAP;

    /* The Z3660's own RAM board: 128 MB the FPGA serves from Zynq DDR at the same addresses, so
       the guest mapping is 1:1. This is what the current Musashi/UAE emulator does with
       RAM = 0x08000000 and what makes the guest's Fast RAM as fast as the JIT can make it. */
    for (s = SEC_FASTRAM; s < SEC_FASTRAM_TOP; s++)
        mmu_table[s] = (s << 20) | MMU_FASTRAM;

    /* Optional 256 MB Z3 RAM board: guest $40000000 (it may move to $50000000 depending on the
       autoconfig order) backed by DDR at 0x20000000. */
    for (s = 0x400; s < 0x500; s++)
        mmu_table[s] = (Z3RAM_DDR_BASE + ((s - 0x400) << 20)) | MMU_FASTRAM;

    /* Guest half of the Zorro III space: trapped (the RTG registers are served by core0 through
       the SHARED handshake, never over the bus). */
    for (s = 0x100; s <= 0x3FF; s++)
        mmu_table[s] = MMU_TRAP;
    for (s = 0x500; s <= 0x7FF; s++)
        mmu_table[s] = MMU_TRAP;


    /* The Z3660 AXI slave on GP1: identity, device. This is how this core reaches the Amiga bus
       (the eight quadrants of the IP) and the FPGA's register file. */
    for (s = (Z3660_AXI_BASE >> 20); s < ((Z3660_AXI_BASE + Z3660_AXI_SPAN) >> 20); s++)
        mmu_table[s] = (s << 20) | MMU_DEVICE;

    /* OCM aliased at OCM_FW_VA: this is where core0's SHARED struct and our scratch words live.
       0xFFFF0000 itself is unreachable (it belongs to the firmware shadow). */
    mmu_table[OCM_FW_VA >> 20] = (OCM_PHYS & 0xFFF00000u) | MMU_DEVICE;

    /* PS peripherals, identity: console (UART1), GPIO bank 0 (IPL / reset / bus request), SLCR and
       the MPCore block (SCU at 0xF8F00000 up to the PL310 at 0xF8F02FFF). */
    for (s = 0xE00; s <= 0xE0F; s++)
        mmu_table[s] = (s << 20) | MMU_DEVICE;
    for (s = 0xF80; s <= 0xF8F; s++)
        mmu_table[s] = (s << 20) | MMU_DEVICE;

    /* The PL video formatter behind the RTG's VBLANK status register (0x17C), at a private alias:
       device, so a guest poll of that register is one load instead of a mailbox round trip. */
    mmu_table[Z3660_VIDEO_FMT_VA >> 20] = ZYNQ_VIDEO_FMT_PHYS | MMU_DEVICE;

    /* $FF000000: the Z3 autoconfig chain the guest reads while it is walking the boards. Trapped
       (the software autoconfig answers it). */
    mmu_table[SEC_Z3_AUTOCONF] = MMU_TRAP;

    /* JIT pool: cached, and it must NOT be reachable from the guest (it is code, not data). */
    for (unsigned i = 0; i < JITPOOL_SIZE_MB; i++)
        mmu_table[(JITPOOL_DDR_BASE >> 20) + i] = (JITPOOL_DDR_BASE + (i << 20)) | MMU_CACHED;

    /* ...and now this firmware's own window. The guest-space loops above trap everything from
       0x100 to 0x3FF, which is exactly where this image is loaded (0x30000000): left like that, the
       first TLB flush after building this map turns every instruction fetch into a prefetch abort
       - and the abort vector itself is trapped, so the core locks up with no output at all.
       Measured on the board: every run stopped one breadcrumb after that flush (B007B01A), no
       matter what else was changed. Keep the window identity and cached, as the bootstrap had it. */
    for (unsigned i = 0; i < CORE1_WINDOW_MB; i++)
        mmu_table[(CORE1_LOAD_BASE >> 20) + i] = (CORE1_LOAD_BASE + (i << 20)) | MMU_CACHED;

    /* The breadcrumb word lives in this one megabyte section: map it DEVICE (uncached), so a plain
       store reaches DDR with no cache maintenance at all. That takes out the only instruction
       between the last breadcrumb seen (B020) and the first one missing (B021): the DCCMVAC clean
       that follows the store. Nothing else uses 0x30700000 - the image occupies the first ~2.4 MB of
       the window and at runtime this code runs from the bootstrap's shadow (0xff8xxxxx). */
    mmu_table[Z3660_BOOT_MARKER_ADDR >> 20] = (Z3660_BOOT_MARKER_ADDR & 0xFFF00000u) | MMU_DEVICE;

    /* And the megabyte above it: the launch-health mirror (feature descriptors, JIT live ring) lives
       there. Uncached for the same reason as the breadcrumb and one more: its writes are telemetry
       someone else reads, so they must reach memory without cache maintenance. It is CORE1 RAM, so
       it is always mapped - a telemetry write can never fault, and a fault inside the fault handler
       is a loop with no exit. */
    mmu_table[LAUNCH_HEALTH_MIRROR_VA >> 20] =
        (LAUNCH_HEALTH_MIRROR_VA & 0xFFF00000u) | MMU_DEVICE;

    /* The diagnostics mailbox (z3660_memmap.h) is in the same regime and for the same reason: the
       JIT writes it from emitted code and m68k_do_rte from between guest frames, and one of them is
       read after a reset. DEVICE also takes out a per-write clean, which is the instruction this
       core is known to die on (see the boot marker above). It sits at 0x3F000000, OUTSIDE the 8 MB
       window the loop above maps, so its section has to be created here first: an unmapped section
       would fault on the first write, and a fault inside the report is a loop with no exit. */
    mmu_table[(Z3660_DIAG_RESERVE_VA >> 20) & 0xFFFu] =
        (Z3660_DIAG_RESERVE_VA & 0xFFF00000u) | MMU_DEVICE;

    /* NOT cleared here. This page is the record of the boot that just ended - the refused RTE
       frames, the bus error and the exec table around it - and DDR keeps its contents across a
       reset, which is the whole point of putting it in a fixed address. Clearing it in the map (as
       this used to) threw the record away before anything could print it: measured, every warm boot
       printed "[DIAG:5] no RTE refusal recorded" and the [DIAG:4]/[DIAG:9] dumps never appeared.
       The reader clears each record once it has printed it (z3660_diag_print). */
}

static uint32_t a9_secondary_actlr;

/* Core #1 of an AMP pair: nobody initialized this core's caches. Invalidate L1 set/way, drop the
   I-cache, the branch predictor and the TLB, and make sure the snoop control unit sees us
   (ACTLR.SMP). The L2 and the SCU itself are core0's business (its BSP owns them). */
static void z3660_a9_secondary_init(void)
{
    /* (1) Architected L1 D-cache invalidate-by-set/way (CSSELR=0 -> CCSIDR). */
    uint32_t ccsidr, ways, sets, la, lb;
    asm volatile("mcr p15,2,%0,c0,c0,0" :: "r"(0u));
    asm volatile("isb");
    asm volatile("mrc p15,1,%0,c0,c0,0" : "=r"(ccsidr));    /* CCSIDR               */
    ways = (ccsidr >> 3) & 0x3ff;                           /* Associativity-1     */
    sets = (ccsidr >> 13) & 0x7fff;                        /* NumSets-1           */
    la   = __builtin_clz(ways);                            /* way shift (A[31:32-A]) */
    lb   = ((ccsidr & 7) + 4);                             /* set shift (L+4)     */
    for (uint32_t w = 0; w <= ways; w++)
        for (uint32_t s = 0; s <= sets; s++) {
            uint32_t sw = (w << la) | (s << lb);           /* set/way format      */
            asm volatile("mcr p15,0,%0,c7,c6,2" :: "r"(sw));   /* DCISW          */
        }
    asm volatile("dsb");

    /* (2) I-cache, branch predictor and TLB invalidate. */
    asm volatile("mcr p15,0,%0,c7,c5,0" :: "r"(0u));       /* ICIALLU             */
    asm volatile("mcr p15,0,%0,c7,c5,6" :: "r"(0u));       /* BPIALL              */
    asm volatile("mcr p15,0,%0,c8,c7,0" :: "r"(0u));       /* TLBIALL             */
    asm volatile("dsb; isb");

    uint32_t actlr;
    asm volatile("mrc p15,0,%0,c1,c0,1" : "=r"(actlr));
    actlr |= (1u << 6);                                    /* ACTLR.SMP: join the SCU */
    asm volatile("mcr p15,0,%0,c1,c0,1" :: "r"(actlr));
    asm volatile("dsb; isb");

    asm volatile("mrc p15,0,%0,c1,c0,1" : "=r"(a9_secondary_actlr));   /* readback for the banner */
}

/* The SCU and the PL310 belong to core0 (its BSP enabled them before kicking this core): we only
   inherit them. Same reasoning as the DE10-Nano port, where Linux owns both. */
static void init_scu(void)
{
    kprintf("[BOOT] init_scu: no-op by design (core0's BSP owns the SCU @ %08x)\n", ZYNQ_SCU_PHYS);
}

static void init_l2c310(void)
{
    kprintf("[BOOT] init_l2c310: no-op by design (core0's BSP enabled the PL310 @ %08x)\n",
            ZYNQ_L2C310_PHYS);
}

/* The ARM clock: core0 programs the PLL and core1 only inherits it - this port never writes SLCR,
   it just reads. Two sources, and they disagree today:

   - the PLL itself, which is the truth: ARM = 33.333 MHz * ARM_PLL_CTRL.FBDIV /
     ARM_CLK_CTRL.DIVISOR, source picked by ARM_CLK_CTRL.SRCSEL (0 = ARM PLL). Reading it back
     cannot drift from core0's tables.
   - SH_arm_freq_code, which is the enum index core0 publishes (main.c: `shared->arm_freq_code =
     config.arm_frequency`). The enum in Z3660/src/config_file.h has SIXTEEN entries
     (667..1300, so FREQ_1067 = 8); the table this file used to trust had seven and clamped
     anything above 6 to 0, which turned a 1067 MHz machine into "667 MHz" in this log.

   CNTFRQ cannot be read back on this SoC, so the global timer is assumed to run at CPU/2 - which
   is what core0 assumes as well (counts_per_second = freq / 2). Only the blitter pacing uses it. */
#define ZYNQ_ARM_PLL_CTRL 0xF8000100u   /* [18:12] FBDIV, [4] BYPASS, [0] RESET */
#define ZYNQ_ARM_CLK_CTRL 0xF8000120u   /* [13:8] DIVISOR, [5:4] SRCSEL      */
#define ZYNQ_PS_CLK_HZ    33333333u     /* the PS reference oscillator      */

static const uint32_t z3660_cpu_mhz[16] = {
    667, 767, 867, 900, 933, 967, 1000, 1033, 1067, 1100, 1133, 1167, 1200, 1233, 1267, 1300
};
static uint32_t g_z3660_cpu_code = 0xffffffffu;
static uint32_t g_z3660_pll_ctrl_raw, g_z3660_pll_clk_raw;

static uint32_t z3660_arm_pll_hz(void)
{
    /* Byte-swapped on purpose, and measured: on the board these two registers read back as
       0x08000400 / 0x0002001f, i.e. exactly the byte-reverse of the 0x00040000 / 0x1F000200 that
       core0 wrote (ps7_init_simple.c). The PS peripheral registers are little-endian and this core
       runs BE8, so a word load swaps. Without the swap FBDIV came out 0 and the guard refused the
       readback, which is why the boot line used to print the table value. */
    uint32_t ctrl = __builtin_bswap32(*(volatile uint32_t *)(uintptr_t)ZYNQ_ARM_PLL_CTRL);
    uint32_t clk  = __builtin_bswap32(*(volatile uint32_t *)(uintptr_t)ZYNQ_ARM_CLK_CTRL);
    uint32_t fbdiv   = (ctrl >> 12) & 0x7Fu;
    uint32_t divisor = (clk >> 8) & 0x3Fu;
    uint32_t srcsel  = (clk >> 4) & 0x3u;

    /* Kept for the boot line: when the readback refuses, these say whether the registers are
       unreadable (all ones / zero) or simply configured in a way this formula refuses. */
    g_z3660_pll_ctrl_raw = ctrl;
    g_z3660_pll_clk_raw  = clk;
    /* Only the ARM PLL feeding the CPU with a locked, non-bypassed PLL is readable this way.
       Full precision on purpose: FBDIV maxes at 78 (1300 MHz), so 33333333 * 78 = 2.6e9 still
       fits in 32 bits and the printed figure is exact instead of rounded to whole kHz. */
    if (srcsel != 0u || (ctrl & ((1u << 4) | 1u)) != 0u || fbdiv == 0u || divisor == 0u)
        return 0u;
    return (ZYNQ_PS_CLK_HZ * fbdiv) / divisor;
}

static void z3660_cpu_clock_refresh(void)
{
    uint32_t code = sh_read(SH_arm_freq_code);
    if (code > 15u)
        code = 0u;
    if (code == g_z3660_cpu_code)
        return;
    g_z3660_cpu_code = code;
    g_cpu_hz = z3660_arm_pll_hz();
    if (g_cpu_hz == 0u)
        g_cpu_hz = z3660_cpu_mhz[code] * 1000000u;    /* fallback: core0's published code */
    g_cntfrq_hz = g_cpu_hz / 2u;
    jit_bltpace_update();
}

static uint32_t rom_hash16(void)
{
    uint32_t h = 0;
    for (int i = 0; i < 16; i++)
        h += *(volatile uint32_t *)(ROM_RESET_VECTOR + (i * 0x8000u));
    return h;
}

static void print_build_id(void)
{
    const uint8_t *build_id_data = &g_note_build_id.bid_Data[g_note_build_id.bid_NameLen];
    kprintf("[BOOT] Build ID: ");
    for (unsigned i = 0; i < g_note_build_id.bid_DescLen; ++i)
        kprintf("%02x", build_id_data[i]);
    kprintf("\n");
}

/* Core 1 enters here, running from the shadow VA with the MMU already on (see
   src/armhf/start.c). Everything below is the Z3660's version of the DE10-Nano boot(). */
void boot(uintptr_t dummy, uintptr_t arch, uintptr_t atags, uintptr_t dummy2)
{
    (void)dummy; (void)arch; (void)atags; (void)dummy2;
    uint32_t tmp, isar, ack_spins = 0;

    /* Marker on the DDR channel (same word the bootstrap asm uses; the MMU is on now and this
       address is inside our own window, so it works either way). 0xB007B003 = boot() started. */
    *(volatile uint32_t *)(uintptr_t)Z3660_BOOT_MARKER_ADDR = 0xB007B003u;
    asm volatile("dsb" ::: "memory");

/* Bring-up breadcrumbs: one DDR word (0x30700008) rewritten at each step of the early init, so
   core0 can tell which call was the last one to complete without needing the UART (which is
   core0's). Emu68 stores big-endian: core0 reads it byte-swapped.
   The clean after each store is not optional: the moment boot() enables the D-cache, a plain
   store sits dirty in this core's L1 and core0 - reading DDR - keeps seeing the previous value.
   That is why every single run reported the same step. DCCMVAC works with the MMU on or off. */
#define BOOT_STEP(v) do { \
        volatile uint32_t *bp = (volatile uint32_t *)(uintptr_t)Z3660_BOOT_MARKER_ADDR; \
        *bp = (v); \
        asm volatile("dsb" ::: "memory"); \
    } while (0)

    BOOT_STEP(0xB007B011);            /* about to touch this core's caches/SCU */

    z3660_a9_secondary_init();

    BOOT_STEP(0xB007B012);            /* secondary init done: caches/BTB/TLB invalidated, SMP */

    asm volatile ("mrc p15, 0, %0, c1, c0, 0" : "=r"(tmp));
    tmp |= (1 << 2) | (1 << 12) | (1 << 11);   /* D-cache, I-cache, branch prediction */
    tmp = (tmp & ~2) | (1 << 22);              /* data accesses are aligned-checked    */
#if EMU68_HOST_BIG_ENDIAN
    tmp |= (1 << 25);                          /* EE: BE exceptions and BE page tables  */
#endif
    asm volatile ("mrc p15, 0, %0, c0, c2, 0" : "=r"(isar));   /* ISAR: what this A9 has */

    BOOT_STEP(0xB007B016);            /* ISAR read */

#if SET_FEATURES_AT_RUNTIME
    if ((isar & 0x0000000f) == 0x00000001) Features.ARM_SUPPORTS_SWP = 1;
    if ((isar & 0x000000f0) == 0x00000010) Features.ARM_SUPPORTS_BITCNT = 1;
    if ((isar & 0x00000f00) == 0x00000100) Features.ARM_SUPPORTS_BITFLD = 1;
    {
        uint32_t MVFR0, MVFR1;
        asm volatile("VMRS %0, MVFR0" : "=r"(MVFR0));
        asm volatile("VMRS %0, MVFR1" : "=r"(MVFR1));
        if ((MVFR0 & 0x00f00000) == 0x00100000) Features.ARM_SUPPORTS_SQRT = 1;
        if ((MVFR0 & 0x000f0000) == 0x00010000) Features.ARM_SUPPORTS_VDIV = 1;
    }
    Features.ARM_SUPPORTS_DIV = 0;             /* the A9 has no integer divide */
#endif

    BOOT_STEP(0xB007B017);            /* ISAR/features block done (VMRS etc.) */

    z3660_build_section_map();

#ifdef EMU68_GUEST_MMU
    {
        /*
            The guest's MMU (src/armhf/guest_mmu.c) shadows the guest's page tables onto this same
            A9 MMU. Everything this firmware touches with its own pointers has to be out of its
            reach, because a shadow section holds only what the guest mapped there: these ranges
            keep the descriptors built above (sec_reserved), so no access of ours can land in the
            gmmu fault path. The guest's own space - chip RAM, ROM, the Z3 windows it walks - is
            deliberately NOT here. The RTG and Z3 RAM windows are reserved when the board is
            configured (boards_z3660.c): until then they are traps like the rest of $10000000.
        */
        extern void gmmu_reserve(uint32_t va, uint32_t mb);
        gmmu_reserve(CORE1_LOAD_BASE, CORE1_WINDOW_MB);        /* $30000000: this image           */
        gmmu_reserve(JITPOOL_DDR_BASE, JITPOOL_SIZE_MB);       /* $30800000: the JIT pool, 64 MB  */
        gmmu_reserve(Z3660_DIAG_RESERVE_VA & 0xFFF00000u, 1u); /* $3F000000: the diagnostics mail */
        gmmu_reserve(Z3660_AXI_BASE, Z3660_AXI_SPAN >> 20);    /* $80000000: the Amiga bus + regs */
    }
#endif

    BOOT_STEP(0xB007B014);            /* the section map is written */

    arm_flush_cache((intptr_t)mmu_table, sizeof(mmu_table));
    BOOT_STEP(0xB007B01A);            /* the map was cleaned out of the D-cache */

    asm volatile("dsb; mcr p15,0,%0,c8,c7,0; dsb; isb" :: "r"(0));   /* publish the map, flush TLB */
    BOOT_STEP(0xB007B01B);            /* TLB flushed: the walks re-read the table */

    /* Only NOW turn the L1 caches on. With them off, everything above - the table writes, the
       flush of the table and the TLB invalidate - runs without a dirty D-cache, which is the state
       the bootstrap and the DE10-Nano port publish their map in. Measured on the board: doing it
       the other way round (caches on, then flush + TLBIALL) is where this core died, one step
       after the flush of the table: the flush drops the dirty lines of the stack of this very
       function, and the next instruction that touches it goes to the weeds. */
    asm volatile ("mrc p15, 0, %0, c1, c0, 0" : "=r"(tmp));
    tmp |= (1 << 2) | (1 << 12) | (1 << 11);   /* D-cache, I-cache, branch prediction */
    tmp = (tmp & ~2) | (1 << 22);              /* data accesses are aligned-checked    */
#if EMU68_HOST_BIG_ENDIAN
    tmp |= (1 << 25);                          /* EE: BE exceptions and BE page tables  */
#endif
    asm volatile ("mcr p15, 0, %0, c1, c0, 0" : : "r"(tmp));
    asm volatile("dsb; isb");

    BOOT_STEP(0xB007B015);            /* SCTLR written: caches, EE (BE tables), unaligned */

    /* From here the section map is live, so the OCM alias (and with it core0's SHARED struct) is
       reachable - nothing before this point may touch it: the bootstrap's own table only maps the
       image and its shadow, everything else is descriptor 0 (fault).

       Marker + handshake. Core 0 writes our entry point into the OCM word 0xFFFFFFF0, does SEV
       and raises shared_data; it then spins until this core clears it - clearing it IS the ack.
       Z3660_emu acks too, but once its transport is armed (main.cpp); here it goes before the
       console, so a console failure can never leave core0 waiting forever. */
    bootprog(0xB0070000);
    BOOT_STEP(0xB007B01C);            /* the OCM write went through (core0 reads it) */

    /* PROBE: the FPGA command is sent BEFORE the ack now. If this store is the one that hangs, the
       machine never acks and core0's timeout diagnostic still shows it, because the breadcrumb
       stays one step behind. If it goes through, the ack follows and this whole stretch is proven.
       It is the command Z3660_emu issues at its startup ("enable ARM bus"); sent again,
       idempotently, from ps_setup_protocol(). */
    ps_enable_arm_bus();
    BOOT_STEP(0xB007B018);            /* the AXI store to the FPGA went through */

    while (sh_read(SH_shared_data) == 0u && ack_spins < 100000000u)
        ack_spins++;
    sh_write(SH_shared_data, 0u);
    BOOT_STEP(0xB007B01D);            /* the boot ack is out: core0 can start on the Amiga bus */

    /* The console. It was switched off during the bring-up because the core was measured to die
       on entry to this function - but that measurement was taken when the port was still broken:
       a negative-length heap doing an 800 MB memset, an unguarded arm_flush_cache and a section
       map that trapped its own image. Z3660_emu prints from this very core to this very UART
       (UART_BASE = ZYNQ_UART1_BASE = 0xE0001000, and the section map marks 0xE00-0xE0F as
       MMU_DEVICE), so the peripheral is reachable from core1 and this should work now.
       wait_txready() is bounded, so a dead peripheral cannot hang the boot forever: it costs the
       poll guard per character, and the B01E breadcrumb inside setup_serial() says if the death
       is still there. */
    setup_serial();
    BOOT_STEP(0xB007B020);            /* console stage passed */

    { extern uint32_t *z3660_stack_guard(void);
      z3660_stack_guard();                /* paint the bottom of arm_stack before anything runs */ }
    kprintf("\n[BOOT] Booting %s\n", bootstrapName);
    kprintf("[BOOT] Entry %08x, code at %p, stack top %p\n",
            (uint32_t)(uintptr_t)_start, (void *)CORE1_LOAD_BASE, tmp_stack_ptr);
    kprintf("[BOOT] core0 handshake: shared_data %s (waited %u spins), we are at %08x\n",
            ack_spins ? "raised, now cleared (ack sent)" : "already 0 (ack sent)",
            ack_spins, (uint32_t)(uintptr_t)&boot);
    print_build_id();
    kprintf("[BOOT] ISAR=%08x, ACTLR=%08x (SMP bit6 %s)\n", isar, a9_secondary_actlr,
            (a9_secondary_actlr & (1u << 6)) ? "OK" : "**MISSING**");
    kprintf("[BOOT] Bootstrap ends at %08x, JIT pool %u MB @ %08x\n",
            (uint32_t)(uintptr_t)&__bootstrap_end, (unsigned)JITPOOL_SIZE_MB, JITPOOL_DDR_BASE);

    bootprog(0xB0070001);            /* past the console stage (restored: it is the beacon) */
    BOOT_STEP(0xB007B021);            /* past the console stage, next: the OCM again */

    /* The duplicate ack that lived here (a second sh_write + BOOT_STEP(B01D)) was left over from
       tonight's experiments - a copy of the real ack above, with no purpose. Removed: if the core
       was dying exactly there, the breadcrumb right above will have caught it. */

    /* The ROM is where core0 left it. Its first two longs are the m68k's reset vector: they are
       what the real A4000 CPU reads, and what the emulated one must start from. */
    g_rom_ssp = BE32(*(volatile uint32_t *)(uintptr_t)ROM_RESET_VECTOR);
    g_rom_pc  = BE32(*(volatile uint32_t *)(uintptr_t)(ROM_RESET_VECTOR + 4));
    BOOT_STEP(0xB007B01D);            /* the ROM reset vector was read: the ack is complete */
    kprintf("[BOOT] Kickstart @ $F80000: SSP=%08x PC=%08x (hash %08x, ext ROM @ $F00000: %08x)\n",
            g_rom_ssp, g_rom_pc, rom_hash16(),
            *(volatile uint32_t *)(uintptr_t)EXTROM_PHYS);
    if (g_rom_pc == 0u || g_rom_pc == 0xffffffffu) {
        kprintf("[BOOT] ** the ROM does not look loaded - core0 must load the Kickstart into "
                "DDR 0x00F80000 before releasing this core; using fallback SSP=%08x **\n",
                M68K_BOOT_SSP_DEFAULT);
        g_rom_ssp = M68K_BOOT_SSP_DEFAULT;
        g_rom_pc  = 0u;
    }
    BOOT_STEP(0xB007B022);            /* past the ROM block, next: the heap */

    /* Local pool for the JIT's own allocations: DDR that this core's own section map covers - the
       loader window, above the ~2.4 MB the image occupies in it. It MUST be a physical address:
       this image is linked in the shadow (0xff8_x_xxx) while the loader copy sits at
       CORE1_LOAD_BASE, so carving a length from a shadow address and a physical one gives a
       negative size and the memset runs off to 800 MB. Measured: the core died right here. */
    void *pool = (void *)(uintptr_t)(CORE1_LOAD_BASE + 0x00500000u);
    uint32_t pool_len = 0x00200000u;
    memset(pool, 0, pool_len);
    tlsf = tlsf_init();
    tlsf_add_memory(tlsf, pool, pool_len);
    kprintf("[BOOT] Local heap %08x..%08x\n", (uint32_t)(uintptr_t)pool,
            (uint32_t)((uintptr_t)pool + pool_len));

    jit_tlsf = tlsf_init_with_memory((void *)(uintptr_t)JITPOOL_DDR_BASE, (uintptr_t)JITPOOL_SIZE_MB << 20);
    kprintf("[BOOT] JIT pool: %u MB @ phys %08x (jit_tlsf=%p)\n",
            (unsigned)JITPOOL_SIZE_MB, JITPOOL_DDR_BASE, jit_tlsf);

    init_scu();
    init_l2c310();

    init_vectors();        /* ARMv7 vector table, VBAR, abort/undef/irq stacks */
    ps_setup_protocol();   /* arm the transport to the Amiga bus                */
    ps_pulse_reset();      /* the Amiga is held in reset until core0 releases it */

    /* Wait for the CPLD to release the Amiga's reset line (MIO 10) before letting the m68k go:
       core0 pulses FPGA_RESET, loads the ROMs, requests the bus and only then lets go. */
    {
        int spins = 0;
        while (!chipset_alive()) {
            for (volatile int i = 0; i < 100000; i++)
                ;                                              /* ~1 ms */
            if ((++spins % 2000) == 0)
                kprintf("[BOOT] still waiting for the Amiga to leave reset (MIO10)...\n");
            if (spins > 15000) {                               /* ~15 s: start anyway, loudly */
                kprintf("[BOOT] Amiga STILL in reset after ~15 s - starting the m68k anyway\n");
                break;
            }
        }
    }
    bootprog(0xB0070002);
    kprintf("[BOOT] Amiga out of reset - starting the m68k at PC=%08x\n", g_rom_pc);

    /* Without a ROM there is no reset vector and nothing to execute: halt with the console up
       rather than spin through the re-boot path at full speed. */
    if (g_rom_pc == 0u) {
        bootprog(0xB00700FF);        /* *** no Kickstart in DDR: halting, the m68k never starts *** */
        kprintf("\n[BOOT] *** no Kickstart in DDR: refusing to start the m68k ***\n\n");
        while (1)
            asm volatile("wfi");
    }
    bootprog(0xB0070003);            /* the ROM reset vector is there: past the ROM check */

    z3660_cpu_clock_refresh();
    kprintf("[BOOT] CPU clock %u Hz (core0 code %u), CNTFRQ assumed %u Hz"
            " [ARM_PLL_CTRL=%08x ARM_CLK_CTRL=%08x]\n",
            (unsigned)g_cpu_hz, (unsigned)g_z3660_cpu_code, (unsigned)g_cntfrq_hz,
            (unsigned)g_z3660_pll_ctrl_raw, (unsigned)g_z3660_pll_clk_raw);

    g_last_rom_hash = rom_hash16();   /* baseline so a same-ROM config-reload is NOT flushed */
    z3660_boards_init();              /* what core0 says this machine has (Z2/Z3 boards) */
    bootprog(0xB0070004);            /* *** entering start_emu(): the m68k emulator runs from here *** */

    /* What CPU model the emulator will present to the Kickstart. The A4000T is a 68060 machine:
       the Kickstart detects the CPU and initialises the screen, the caches and the bus very
       differently for a 040/060 than for a 020. This is the value the build selected
       (EMU68_CPU040_DEFAULT); visible here because there is no console. */
    {
        extern int CpuModel;
        extern int CpuModelGet(void) __attribute__((weak));
        uint32_t tag = (CpuModel == 2) ? 0xB0070060u      /* 68060 */
                     : (CpuModel == 1) ? 0xB0070040u      /* 68040 */
                                       : 0xB0070020u;     /* 68EC020 */
        bootprog(tag);
        (void)CpuModelGet;
    }
    start_emu((void *)(intptr_t)g_rom_pc);
    while (1);
}

/* ============================================================================================
   The m68k runtime loop. Ported from src/de10nano/start_de10nano.c with the DE10-Nano/MiSTer
   parts removed (no seam health mirror, no share doorbell, no board models, no 3D agent, no
   clock-manager readout); everything else - the dispatch, the IPL handling, the exception frames
   and the fast-dispatch trampoline - is the same code and must be kept in step with it.
   ============================================================================================ */

extern int DisableFPU;
#ifdef EMU68_OMMX
extern int EnableOMMX;
#endif
#ifdef EMU68_CPU040
extern int CpuModel;
#endif

extern unsigned int ps_read_8(unsigned int address);
extern unsigned int ps_read_16(unsigned int address);
extern unsigned int ps_read_32(unsigned int address);
extern void ps_write_8(unsigned int address, unsigned int data);
extern void ps_write_16(unsigned int address, unsigned int data);
extern void ps_write_32(unsigned int address, unsigned int data);

/* Guest memory, split by the section map: chip RAM and the Zorro space are answered by the Amiga
   board over the bus, everything else is DDR this core reads and writes directly (big-endian,
   like the m68k). */
static inline uint32_t guest_read_32(uint32_t a) {
    return (a < 0x200000u) ? ps_read_32(a) : BE32(*(volatile uint32_t *)(uintptr_t)a);
}
static inline uint16_t guest_read_16(uint32_t a) {
    return (a < 0x200000u) ? (uint16_t)ps_read_16(a) : BE16(*(volatile uint16_t *)(uintptr_t)a);
}
static inline void guest_write_32(uint32_t a, uint32_t v) {
    if (a < 0x200000u) ps_write_32(a, v); else *(volatile uint32_t *)(uintptr_t)a = BE32(v);
}
static inline void guest_write_16(uint32_t a, uint16_t v) {
    if (a < 0x200000u) ps_write_16(a, v); else *(volatile uint16_t *)(uintptr_t)a = BE16(v);
}

/* ---- Diagnostics mailbox reader (z3660_memmap.h) ----------------------------------------------
   The writers cannot print: one is code the JIT emits, the other runs between two guest frames, and
   on the console core 0 shares with us those lines were the ones that kept disappearing. They leave
   the record in the reserved DEVICE page instead, and this prints it - short lines, fixed labels, at
   the one moment the guest is not running (the PC==0 path, i.e. the refused frame just happened). */
static void z3660_diag_print(void)
{
    volatile uint32_t *m;

    /* Two refused frames, in order (+0x100 and +0x300): the first is the one that made the stack
       shift, the second is what the shifted stack looks like. Printed with the slot number so they
       are never confused. */
    for (uint32_t slotno = 0; slotno < 2; slotno++) {
        volatile uint32_t *m = (volatile uint32_t *)
            (uintptr_t)(Z3660_DIAG_RESERVE_VA + 0x100u + slotno * 0x200u);
        uint32_t words = m[1] & 0xFFu;

        if (m[0] != Z3660_DIAG_MAGIC_RTE)
            continue;
        kprintf("[DIAG:1] #%u rte fmt%u SR=%04x PC=%08x SP=%08x\n", (unsigned)slotno,
                (unsigned)(m[1] >> 16), (unsigned)(m[2] & 0xFFFFu), (unsigned)m[3], (unsigned)m[4]);
        for (uint32_t i = 0; i + 8 <= words; i += 8)
            kprintf("[DIAG:2] #%u sp%+03d: %04x %04x %04x %04x %04x %04x %04x %04x\n", (unsigned)slotno,
                    (int)(i * 2u) - 8,
                    (unsigned)(m[5 + i + 0] & 0xFFFFu), (unsigned)(m[5 + i + 1] & 0xFFFFu),
                    (unsigned)(m[5 + i + 2] & 0xFFFFu), (unsigned)(m[5 + i + 3] & 0xFFFFu),
                    (unsigned)(m[5 + i + 4] & 0xFFFFu), (unsigned)(m[5 + i + 5] & 0xFFFFu),
                    (unsigned)(m[5 + i + 6] & 0xFFFFu), (unsigned)(m[5 + i + 7] & 0xFFFFu));
        m[0] = 0;
    }

    m = (volatile uint32_t *)(uintptr_t)Z3660_DIAG_RESERVE_VA;     /* +0x000: last JIT exception */
    if (m[0] == Z3660_DIAG_MAGIC_EXC) {
        kprintf("[DIAG:3] exc #%u vec=%03x fmt=%u SR=%04x\n",
                (unsigned)m[4], (unsigned)(m[1] & 0xFFFu), (unsigned)(m[1] >> 12), (unsigned)(m[3] & 0xFFFFu));
    }

    m = (volatile uint32_t *)(uintptr_t)(Z3660_DIAG_RESERVE_VA + 0x400u);  /* bus-error record */
    if (m[0] == Z3660_DIAG_MAGIC_BERR) {
        kprintf("[DIAG:4] berr a1=%08x a1win=%08x a3=%08x a6=%08x\n",
                (unsigned)m[1], (unsigned)m[2], (unsigned)m[3], (unsigned)m[5]);
        if (m[0x30]) {
            kprintf("[DIAG:9] walk table %08x (rows of 4 longs, 0x10 apart)\n", (unsigned)m[0x30]);
            for (uint32_t r = 0; r < 8; r++)
                kprintf("[DIAG:A] +%02x: %08x %08x %08x %08x\n", (unsigned)(r * 16u),
                        (unsigned)m[0x10 + r], (unsigned)m[0x11 + r],
                        (unsigned)m[0x12 + r], (unsigned)m[0x13 + r]);
        }
    }

    /* Both are cleared once printed, so the summary that prints them is not repeated at every
       reset: the page is DEVICE, a plain store reaches DDR here. */
    ((volatile uint32_t *)(uintptr_t)Z3660_DIAG_RESERVE_VA)[0] = 0;
    ((volatile uint32_t *)(uintptr_t)(Z3660_DIAG_RESERVE_VA + 0x400u))[0] = 0;
    asm volatile("dsb" ::: "memory");
}

/* The RTE refusals seen before this boot. Read straight out of the mailbox at the very start of the
   loop - before anything could clear it - because they are also the record of a boot that ended in a
   reset or a Guru instead of reaching the PC==0 path. The ring keeps the last eight. */
static void z3660_diag_ring_print(void)
{
    volatile uint32_t *m = (volatile uint32_t *)(uintptr_t)Z3660_DIAG_RESERVE_VA;

    /* The page itself, before anything is trusted: which descriptor the section carry, and what the
       words hold. Twice now this page read back impossible values (a "ring" of 52469985 and then of
       1986068454), which means either the DEVICE mapping was lost - and then the access goes to the
       cached section instead - or something else writes there. One line separates the two. */
    extern uint32_t mmu_table[4096];

    /* Is that address really DDR of this core? Write a pattern into the last word of the page and
       read it back through the same mapping. A mismatch means the section points at memory that is
       not ours (an alias of the image, of the guest's DDR, of anything), and then nothing read out
       of this page means what it says - which is what the impossible "record" values have been
       telling us. Done here, once, before any writer touches the page. */
    {
        volatile uint32_t *probe = (volatile uint32_t *)(uintptr_t)(Z3660_DIAG_RESERVE_VA + Z3660_DIAG_RESERVE_LEN - 4u);
        uint32_t saved = *probe;
        *probe = 0x5A5AA5A5u;
        asm volatile("dsb" ::: "memory");
        kprintf("[DIAG:C] mailbox probe %08x: wrote 5A5AA5A5, read %08x %s\n",
                (unsigned)Z3660_DIAG_RESERVE_VA, (unsigned)*probe,
                (*probe == 0x5A5AA5A5u) ? "(RAM)" : "(NOT ours)");
        *probe = saved;
    }

    kprintf("[DIAG:B] mailbox va=%08x l1=%08x (device %08x cached %08x) first=%08x %08x %08x %08x\n",
            (unsigned)Z3660_DIAG_RESERVE_VA,
            (unsigned)mmu_table[(Z3660_DIAG_RESERVE_VA >> 20) & 0xFFFu],
            (unsigned)MMU_DEVICE, (unsigned)MMU_CACHED,
            (unsigned)m[0], (unsigned)m[1], (unsigned)m[2], (unsigned)m[3]);

    /* The rest of the page first: the bus-error record and the exec table around the fault (this is
       what the reader used to lose, because the map cleared the page before anything printed it),
       and the last refused RTE frame with its stack words. */
    z3660_diag_print();

    if (m[4] == 0) {
        kprintf("[DIAG:5] no RTE refusal recorded before this boot\n");
        return;
    }
    kprintf("[DIAG:5] RTE refusals before this boot: %u\n", (unsigned)m[4]);
    for (uint32_t i = 0; i < 8 && i < m[4]; i++) {
        if (m[6 + i * 4 + 0] == 0)
            continue;
        kprintf("[DIAG:6] #%u vec=%03x fmt=%u SR=%04x\n",
                (unsigned)m[6 + i * 4 + 0], (unsigned)(m[6 + i * 4 + 1] & 0xFFFu),
                (unsigned)(m[6 + i * 4 + 1] >> 12), (unsigned)(m[6 + i * 4 + 2] & 0xFFFFu));
    }
    m[4] = 0;                                  /* printed once */
    asm volatile("dsb" ::: "memory");
}

int ommx_guest_read32(uint32_t a, uint32_t *v)
{
    if (a < 0x200000u) {
        if (a > 0x200000u - 4u) return 0;
        *v = guest_read_32(a);
        return 1;
    }
    if ((a >> 20) != ((a + 3u) >> 20)) return 0;
    uint32_t d = mmu_table[a >> 20];
    if ((d & 0x77FFFu) != (MMU_FASTRAM & 0x77FFFu)) return 0;     /* a section, TEX/C/B/AP as Fast RAM (AP[2] ignored) */
    *v = BE32(*(volatile uint32_t *)(uintptr_t)a);
    return 1;
}

/* Delivery counters: the heartbeat uses them to say whether the guest is being interrupted at a
   sane rate (a 50 Hz VBLANK) or storming, and whether the pc handed to it ever moves. */
volatile uint32_t g_int_count = 0;
volatile uint32_t g_last_int_pc = 0;
/* Per level, plus how many times the dispatcher entered its poll block. Level 3 is the wall clock:
   the Amiga raises VERTB at 50 Hz, so (delta level 3) = 20 ms per unit and every other rate is read
   off the same line. `polls` against `edges` says whether the wake is doing its job (polls should
   track edges, not the 32-unit countdown). */
volatile uint32_t g_int_lvl[8] = { 0 };
volatile uint32_t g_poll_count = 0;
/* The dispatch breadcrumb read by the bus-error report (chipset_backend_z3660.c): where the guest
   came FROM when a cycle does not answer. On a jump into nowhere the faulting address equals the
   PC, so only the previous unit says which code handed out the bad pointer. */
volatile uint32_t g_dispatch_pc = 0, g_dispatch_prev = 0;
/* Set by the Z3660 board code when the traces are armed (z3660_trace_arm in chipset_backend):
   from then on the loop answers "am I still passing, and where is the guest" every 64 passes. */
volatile uint32_t g_trace_armed __attribute__((used)) = 0;
/* Set by the timer's first firing: from then on the abort path prints its breadcrumbs, so the LAST
   one is the abort that never came back. The timer fires exactly once before the machine goes
   silent, which is what makes it the perfect trigger for this. */
volatile uint32_t g_trap_trace = 0;
/* The guest's PC, refreshed every loop pass. When the guest disappears into a loop the JIT closes,
   the loop stops passing and this is left holding where the guest entered it - which is the only
   thing the interrupt handler (the one code that keeps running) has to report. */
volatile uint32_t g_guest_pc_live = 0;

static void take_m68k_interrupt(struct M68KState *m68k, int level)
{
    GMMU_SPACE_SUPER();          /* the handler runs in the supervisor space (as the DE10 does) */
    uint32_t vbr = BE32(m68k->VBR);
    uint32_t handler;

    /* Step-by-step trace of the ONE path everything else depends on. Each step prints, so a stall
       inside here is pinpointed instead of guessed: vbr -> vector read -> stack frame -> done. */
    static int itrace = 0;
    int trace = (itrace > 0);
    if (trace) { itrace--; kprintf("[JIT:IX] enter level=%d vbr=%08x SR=%04x PC=%08x\n",
                                   level, vbr, BE16(m68k->SR), BE32(m68k->PC)); }

    handler = guest_read_32(vbr + 0x60 + level * 4);
    if (trace) kprintf("[JIT:IX] vector read @%08x -> handler=%08x\n", vbr + 0x60 + level * 4, handler);

    if (handler == 0) {
        static int nullvec_warns = 4;
        if (nullvec_warns > 0)
            kprintf("[JIT:INT] *** level %d autovector is 0 (VBR=%08x) - interrupt NOT taken ***%s\n",
                    level, vbr, (--nullvec_warns == 0) ? " (further warnings silenced)" : "");
        GMMU_SPACE_SYNC(m68k);  /* not taken: back to the space SR names */
        return;
    }

    uint16_t sr = BE16(m68k->SR);
    uint32_t pc = BE32(m68k->PC);

    g_int_count++;
    if ((unsigned)level < 8u)
        g_int_lvl[level]++;
    g_last_int_pc = pc;

    if (!(sr & SR_S)) {
        m68k->USP.u32  = m68k->A[7].u32;
        m68k->A[7].u32 = m68k->ISP.u32;
    } else if (sr & SR_M) {
        m68k->MSP.u32  = m68k->A[7].u32;
        m68k->A[7].u32 = m68k->ISP.u32;
    }

    uint32_t sp = BE32(m68k->A[7].u32);
    if (trace) kprintf("[JIT:IX] pushing frame at sp=%08x\n", sp);

    sp -= 2; guest_write_16(sp, (uint16_t)(0x60 + level * 4));   /* format 0 | autovector offset */
    sp -= 4; guest_write_32(sp, pc);
    sp -= 2; guest_write_16(sp, sr);
    m68k->A[7].u32 = BE32(sp);
    if (trace) kprintf("[JIT:IX] frame written, new sp=%08x\n", sp);

    uint16_t newsr = (uint16_t)((((sr & ~SR_IPL) | (level << 8)) | SR_S) & ~(SR_T0 | SR_T1 | SR_M));
    m68k->SR = BE16(newsr);
    m68k->PC = BE32(handler);

    m68k->STOP_REQ = 0;

    static int int_trace = 12;      /* a dozen is enough to see the first deliveries; 200 buried the
                                       rest of the log (the guest takes IPLs by the hundred). */
    if (int_trace > 0)
        kprintf("[JIT:INT] IPL=%d: frame@%08x savedPC=%08x savedSR=%04x -> handler=%08x newSR=%04x%s\n",
                level, sp, pc, sr, handler, newsr,
                (--int_trace == 0) ? " (further IPL traces silenced; -DEMU68_INT_TRACE for all)" : "");
}

#ifdef EMU68_CPU040
extern int CpuModel;
#endif
/* Which stack an RTE reads its frame from, and where A7 goes when it is done.
 *
 * A 68k has three stack pointers and the RTE does not always work on the one that is in A7: an RTE
 * executed in USER mode pops from USP, and only an RTE executed with S=1 pops from ISP (or MSP when
 * M=1 too). Reading A7 unconditionally means that an RTE in user mode read the SUPERVISOR stack,
 * which is not where its frame is - measured as "UNKNOWN exception frame format 5 (word 5e81) at
 * SSP 08002328" while the real fmt4 frame of the same boot sat at 080022EC, i.e. exactly one
 * 60-byte format-7 frame further down. Each of those recoveries then moved the wrong pointer, the
 * displacement accumulated, and the third pass put a frame on top of another: PC=0, restart, and
 * the guest comes back in the same place.
 *
 * `current` is the SR the CPU is running with NOW (what selects the stack), `restored` is the SR
 * the frame is about to put back (what decides where the popped stack pointer lands). */
static inline uint32_t rte_stack_get(struct M68KState *m68k)
{
    uint16_t cur = BE16(m68k->SR);
    /* A[7] is THE live stack pointer in this port: the dispatch loop keeps it coherent from one
       unit to the next, while ISP/MSP are only written on the paths that switch modes. Reading
       ISP here (as a first version did) returned 0x11144EF5 - the reset vector's "1111 4EF9"
       signature, i.e. garbage that is not even a stack - and the RTE then refused every frame.
       So: user mode reads USP (which IS maintained), supervisor mode reads A7. */
    if (!(cur & SR_S))
        return BE32(m68k->USP.u32);
    return BE32(m68k->A[7].u32);
}

/* Leave `sp` as the stack pointer the restored SR calls for, exactly as the CPU does: with S=0 A7
 * becomes USP, with S=1&M=1 it becomes MSP, otherwise it becomes ISP. */
static inline void rte_stack_put(struct M68KState *m68k, uint16_t restored_sr, uint32_t sp)
{
    /* A7 always comes out of the RTE with the popped pointer; the per-mode stack fields are
       kept in step so the next switch to user mode (or a later RTE) finds the right value. */
    m68k->A[7].u32 = BE32(sp);
    if (!(restored_sr & SR_S))
        m68k->USP.u32 = m68k->A[7].u32;
    else if (restored_sr & SR_M)
        m68k->MSP.u32 = m68k->A[7].u32;
    else
        m68k->ISP.u32 = m68k->A[7].u32;
}

/* Painter and reader of the stack guard word. The park that kills this core always shows
   SP=FFFFFF20 with `overrun 6801184`, i.e. a stack pointer that is not a pointer at all - and the
   only way to know whether that happened before or inside the call that was running is to have a
   word at the bottom of the stack that a growing stack cannot overwrite without being seen. */
uint32_t *z3660_stack_guard(void)
{
    static uint32_t *guard = 0;
    if (!guard) {
        extern uint32_t *z3660_arm_stack_low(void);        /* armhf/start.c */
        guard = z3660_arm_stack_low();                     /* the real bottom of arm_stack */
        *guard = 0x5A5AA5A5u;
    }
    return guard;
}

void m68k_do_rte(struct M68KState *m68k)
{
    uint16_t cur_sr = BE16(m68k->SR);
    uint32_t sp = rte_stack_get(m68k);
    /* Both the supervisor and the user stack live in RAM this core reads identity mapped, so the
       frame is read the same way in either mode; cur_sr is reported with the refusal so the mode
       that picked the wrong stack is visible in the log. */
    (void)cur_sr;

    /* A frame read from a stack pointer that is not this guest's is not a frame: it is whatever
       memory happens to be there. Resuming at its "PC" then takes the port into an access that
       never comes back (measured: the log stops right after "recovering", with no heartbeat, i.e.
       the guest never ran again). So the resume is only taken when the PC it yields is somewhere
       this machine decodes - chip RAM, the ROMs, Fast RAM or the Z3 board - and the SP is inside
       Fast RAM or Z3 too. Otherwise the refusal path takes over, which is the old, visible one. */
    {
        int sp_ok = (sp >= 0x08000000u && sp < 0x10000000u) || (sp >= 0x40000000u && sp < 0x50000000u);
        if (!sp_ok || (sp & 1u)) {
            kprintf("[JIT:RTE] SSP %08x is not guest stack - not reading the frame\n", sp);
            m68k->PC = 0;
            return;
        }
    }

    uint16_t sr = guest_read_16(sp);
    uint32_t pc = guest_read_32(sp + 2);

    /* Where an m68k can legitimately resume: chip RAM (0..2 MB), the Kickstart/extended ROM,
       Fast RAM and the Z3 board. Anything else means the "frame" was not one. */
    {
        int pc_ok = (pc < 0x00200000u)
                 || (pc >= 0x00E00000u && pc < 0x01000000u)
                 || (pc >= 0x08000000u && pc < 0x10000000u)
                 || (pc >= 0x40000000u && pc < 0x50000000u);
        if (!pc_ok) {
            kprintf("[JIT:RTE] frame PC %08x is not in a decoded range (SP %08x) - not resuming\n", pc, sp);
            m68k->PC = 0;
            return;
        }
    }

    {
        uint16_t fmtword = guest_read_16(sp + 6);
        switch (fmtword >> 12)
        {
            case 0:  sp += 8;  break;                  /* short frame                      */
            case 1:  sp += 8;  break;
            case 2:
            case 3:  sp += 12; break;                  /* +instruction/effective address   */
            case 4:
                /* The group-0 format-4 frame is DIFFERENT on a 040/060 and on an 020, and this
                   switch used to apply the 020 size to both:
                     020:  6 (short frame) + 2 (FVoR) + 4 (FA)             = 16 bytes
                     040/060: 6 + 2 (FVoR) + 4 (CACR) + 4 (FA) + 2*4 (FData) = 20 bytes
                   With 16 on a 68060 every RTE left the stack 4 bytes short, so the next RTE read a
                   shifted frame (measured: "UNKNOWN exception frame format 12 (word cb95)" right after
                   an otherwise perfect fmt4 frame with SR=2710 PC=00F80C74), then PC=0, then the
                   restart and the Guru. Format 7 (instruction error) is the one that grows to 60,
                   which is why only that case looked at the CPU model. */
                sp += CPUMODEL_HAS_040_REGS(CpuModel) ? 20 : 16;
#if 1 /* Z3660_RTE_FMT4_TRACE: always on - the build must not depend on -D flags */
                {
                    static uint32_t seen = 0;
                    if (seen++ < 4)
                        kprintf("[JIT:RTE] fmt4 popped as %s (%u bytes) SR=%04x PC=%08x\n",
                                CPUMODEL_HAS_040_REGS(CpuModel) ? "040/060" : "020",
                                (unsigned)(CPUMODEL_HAS_040_REGS(CpuModel) ? 20 : 16),
                                (unsigned)BE16(sr), (unsigned)pc);
                }
#endif
                break;
#ifdef EMU68_CPU040
            case 7:
                if (CPUMODEL_HAS_040_REGS(CpuModel)) { sp += 60; break; }
                /* fallthrough to the loud refuse when presenting an 020 */
#endif
            default: {
                uint16_t fw = (sp == BE32(m68k->A[7].u32)) ? fmtword : guest_read_16(sp + 6);
                kprintf("[JIT:RTE] *** UNKNOWN exception frame format %d (word %04x) at SSP %08x "
                        "(from SR=%04x: %s stack) - refusing to pop ***\n",
                        fw >> 12, fw, sp, (unsigned)cur_sr,
                        (cur_sr & SR_S) ? ((cur_sr & SR_M) ? "master" : "supervisor") : "user");
#if 1 /* Z3660_RTE_RECOVER: always on - the build must not depend on -D flags */
                /* A frame this 68k would never pop is a dead end: PC=0 makes start_emu restart the
                   guest from the ROM vector, which loses whatever it was doing and (with a bad stack)
                   comes back as a Guru. The frames the emulator does not model are group-2 address
                   errors (format 0xA) and group-1 bus errors (format 0xC), and both are real m68k
                   frames of a known size: popping them is what the CPU would do, and the handler
                   that ran already dealt with the fault. The record stays in the mailbox
                   (z3660_diag_print) so the event is not lost - this only stops the restart.

                   The size rule, from the 68000/68020 manuals: formats 0xA and 0xC carry a
                   16-bit instruction pipe (10 bytes); formats 0x8, 0x9, 0xB and 0xD carry 32-bit
                   ones (12 bytes); 0xE adds one long (16). Anything else keeps the old behaviour. */
                uint32_t extra;
                switch (fw >> 12) {
                    case 0x9:
                    case 0xB:
                    case 0xD: extra = 12; break;
                    case 0xA:
                    case 0xC: extra = 10; break;
                    /* Group 1/2 coprocessor & format errors: 6 + 2 (FVoR) + 4 (FADDR) + 4 (FData),
                       i.e. 16 - the same size as format 4 but with ONE data long, not two.
                       Format 5 was missing here, so it fell into `default: extra = 0`: the frame
                       was "popped" by zero bytes, sp never moved and the very next RTE read the
                       same word again - an endless refusal loop that looks like "the machine no
                       longer boots" (measured: `recovering: popping 0 bytes as fmt5`, word 5e81). */
                    case 0x5:
                    case 0x6:
                    case 0xE: extra = 16; break;
                    default:  extra = 0;  break;
                }
                /* An exception frame pushed while the CPU ran in supervisor mode ALWAYS has S=1 in
                   the SR it saved. Measured: SR=0x0000 with A7 != USP - that is not a frame, it is
                   the middle of the stack, and popping 16 bytes from there is how the ISP kept
                   drifting (A7=0800231a, ISP=08002322 a few rounds later). */
                if (!(sr & SR_S) && (sp != BE32(m68k->USP.u32))) {
                    kprintf("[JIT:RTE] not a frame: SR=%04x has S=0 but SP=%08x is not USP %08x "
                            "(A7=%08x ISP=%08x) - stacks untouched\n",
                            (unsigned)sr, (unsigned)sp, (unsigned)BE32(m68k->USP.u32),
                            (unsigned)BE32(m68k->A[7].u32), (unsigned)BE32(m68k->ISP.u32));
                    m68k->PC = 0;
                    return;
                }
                if (extra == 0) {
                    /* Nothing to pop means there is no way to make progress: reporting it and going
                       back to the old stop is better than a silent loop on the same frame. */
                    kprintf("[JIT:RTE] fmt%u (word %04x) has no known size - stopping instead of "
                            "looping on it\n", (unsigned)(fw >> 12), fw);
                    m68k->PC = 0;
                    return;
                }
                /* Before spending the frame: is the VECTOR VALID? Formats 0..7 carry the vector in
                   bits 7..0, so anything above 0xFF is not a vector - and by then the "frame" is not
                   a frame either, it is an opcode. Measured twice: word 0x5E81 is the opcode
                   `subq.l #7,d1` sitting 0x20 bytes above the bus error's A7 (A7=08002308, RTE at
                   08002328). Popping 16 bytes there moved the stack past real data and the next
                   RTE was handed A7=0, which start_emu turns into a restart - one full boot lost per
                   round. Stopping here reports WHERE the stack was already wrong and leaves every
                   pointer untouched. */
                /* Formats 0..7 keep the vector in the low byte; 8..15 have 11 bits for it. 0xFF (or
                   0xFFF in the second group) is the "no vector" marker these frames carry when the
                   CPU could not attribute the fault; anything else is a real vector and the frame
                   IS a frame. A first version of this guard compared against 0xFF for both groups
                   and therefore rejected 0x5E81 (format 5, vector 0x81 = 129, perfectly legal) -
                   which is why the log never showed the new line. */
                {
                    unsigned fmt_n = (unsigned)(fw >> 12);
                    unsigned vec_n = (fmt_n <= 7u) ? (unsigned)(fw & 0x00FFu)
                                                  : (unsigned)(fw & 0x0FFFu);
                    if (vec_n == ((fmt_n <= 7u) ? 0xFFu : 0xFFFu)) {
                        kprintf("[JIT:RTE] SSP carries a no-vector marker: word %04x (format %u) at "
                                "%08x, A7=%08x ISP=%08x - not touching the stacks\n",
                                fw, fmt_n, (unsigned)sp,
                                (unsigned)BE32(m68k->A[7].u32), (unsigned)BE32(m68k->ISP.u32));
                        m68k->PC = 0;
                        return;
                    }
                }
                /* 0xC0F2 is not a frame any 68k pushes: 0xC in the format nibble, 0x0F2 in the
                   vector field, which only holds 0..0xFF. The one thing on a 68k that carries
                   0xC0F2 is `move.w #0xC0F2,-(sp)` - the value Kickstart/exec push before calling
                   a routine through a "rte as return" trampoline. So this is not a fault frame at
                   all; it is that pattern, and no byte count can be derived from it. Treat it as
                   the instruction it is: the word in the vector slot belongs to the caller's
                   context, so drop the whole word (PC+SR+the word) and continue at PC - what the
                   trampoline was reaching for, and what stops PC=0 turning this into a reset. */
                if (fw == 0xC0F2u || fw == 0xC095u) {
                    kprintf("[JIT:RTE] fmt12 word %04x is a `move.w #%04x,-(sp)` context word, not a "
                            "frame: resuming at PC=%08x SR=%04x\n",
                            fw, fw, pc, sr);
                    m68k->SR = BE16(sr);
                    /* Same rule as everywhere else: the popped stack pointer lands wherever the
                       restored SR says (USP / MSP / ISP), not blindly in A7. */
                    rte_stack_put(m68k, sr, sp + 8);    /* 2 (word) + 4 (PC) + 2 (SR) */
                    m68k->PC = BE32(pc);
                    return;
                }
                kprintf("[JIT:RTE] recovering: popping %u bytes as fmt%u (word %04x, SR=%04x PC=%08x)\n",
                        (unsigned)extra, (unsigned)(fw >> 12), fw, (unsigned)sr, (unsigned)pc);
                /* The frame around the one just read: a stack that is off by a few longs shows up
                   here as a word that belongs to the neighbouring frame (SR, PC or the vector of
                   the previous exception). Printed twice per boot so it cannot flood. */
                {
                    static uint32_t shown = 0;
                    if (shown++ < 2) {
                        kprintf("[JIT:RTE]   sp-08: %04x %04x %04x %04x | sp+00: %04x %04x %04x %04x"
                                " | sp+08: %04x %04x %04x %04x\n",
                                guest_read_16(sp - 8), guest_read_16(sp - 6),
                                guest_read_16(sp - 4), guest_read_16(sp - 2),
                                guest_read_16(sp + 0), guest_read_16(sp + 2),
                                guest_read_16(sp + 4), guest_read_16(sp + 6),
                                guest_read_16(sp + 8), guest_read_16(sp + 10),
                                guest_read_16(sp + 12), guest_read_16(sp + 14));
                    }
                }
                if (extra) {
                    m68k->SR = BE16(sr);
                    /* One rule for all three cases, and the one that was here before was wrong in
                       two of them: with S=1 it wrote ISP even when the popped SR selected MSP, and
                       with S=0 it wrote ISP for a stack it had no business touching. */
                    rte_stack_put(m68k, sr, sp + extra);
                    m68k->PC = BE32(pc);
                    return;
                }
#endif
                m68k->PC = 0;                          /* stops start_emu, beacon-visible  */
                return;
            }
        }
    }

#if 1 /* Z3660_EXC_DUMP: always on - the build must not depend on -D flags */
    /* The other end of the [JIT:EXC] lines: an RTE pops a frame whose format says who pushed it.
       Format 12 for a bus error (vector 2) or an address error (vector 3) means the 68k raised it
       itself - an emulated CPU cannot generate those. Nothing is printed from HERE: the dump goes to
       the diagnostics mailbox (Z3660_DIAG_RESERVE_VA, a DEVICE page, see z3660_memmap.h) and the
       boot summary prints it, so a UART line never lands between two guest frames - which is how
       this dump kept getting lost. Layout at +0x100: [0]=DIAG_MAGIC_RTE, [1]=fmt<<16|words, [2]=SR,
       [3]=PC, [4]=SP, [5..]=the words at SP. A refusal leaves the stack exactly as it was, so the
       next RTE refuses again and the PC never moves. */
    {
        static uint32_t seen = 0;

        /* Record EVERY refused frame, not just the first: the first one is the fmt4 that is now
           popped correctly, and the interesting one is whichever comes next (the shifted frame).
           Two slots of 0x100 words: +0x100 and +0x300 - the reader shows both, so the sequence can be
           compared word by word. */
        if (seen < 2) {
            volatile uint32_t *slot = (volatile uint32_t *)
                (uintptr_t)(Z3660_DIAG_RESERVE_VA + 0x100u + seen * 0x200u);
            uint16_t fw = guest_read_16(sp + 6);
            seen++;
            slot[0] = Z3660_DIAG_MAGIC_RTE;
            slot[2] = (sr & 0xFFFFu);
            slot[3] = pc;
            slot[4] = sp;
            /* From sp-8, not from sp: the first dump showed FVoR/FAddr where SR/PC had to be, i.e.
               the frame did not start where the RTE thought it did. Words before the pointer are
               what tells the shift apart - and a 4-byte difference is exactly what a fmt4 popped with
               the 020 size instead of the 040/060 one would leave. Slot: [5]=sp-8 .. [5+15]=sp+22. */
            for (uint32_t i = 0; i < 16; i++)
                slot[5 + i] = guest_read_16(sp - 8u + i * 2u);
            slot[1] = ((uint32_t)(fw >> 12) << 16) | 16u;
            asm volatile("dsb" ::: "memory");
            slot[0] = Z3660_DIAG_MAGIC_RTE;
        }
    }
#endif

    m68k->SR = BE16(sr);
    if (!(sr & SR_S)) {
        m68k->ISP.u32  = BE32(sp);
        m68k->A[7].u32 = m68k->USP.u32;
    } else if (sr & SR_M) {
        m68k->ISP.u32  = BE32(sp);
        m68k->A[7].u32 = m68k->MSP.u32;
    } else {
        m68k->A[7].u32 = BE32(sp);
    }
    m68k->PC = BE32(pc);
    ommx_banks_switch_point(m68k, 0);
    GMMU_SPACE_SYNC(m68k);       /* the frame's SR names which of the two roots translates from here */
}

void m68k_do_move_to_sr(struct M68KState *m68k)
{
    uint16_t oldsr = BE16(m68k->SR);
    uint16_t newsr = (uint16_t)(m68k->MOVE2SR_VAL & 0xf71f);
    int old_s = (oldsr & SR_S) != 0, old_m = (oldsr & SR_M) != 0;
    int new_s = (newsr & SR_S) != 0, new_m = (newsr & SR_M) != 0;
    if (old_s != new_s || old_m != new_m) {
        if      (!old_s) m68k->USP.u32 = m68k->A[7].u32;
        else if ( old_m) m68k->MSP.u32 = m68k->A[7].u32;
        else             m68k->ISP.u32 = m68k->A[7].u32;
        if      (!new_s) m68k->A[7].u32 = m68k->USP.u32;
        else if ( new_m) m68k->A[7].u32 = m68k->MSP.u32;
        else             m68k->A[7].u32 = m68k->ISP.u32;
    }
    m68k->SR = BE16(newsr);
    m68k->MOVE2SR_REQ = 0;
    if (old_s && !new_s)
        ommx_banks_switch_point(m68k, 1);
    GMMU_SPACE_SYNC(m68k);       /* MOVE to SR is where a task changes mode: the DE10 has had this
                                    from the start and this port never did - which is the whole
                                    difference between the two boards for MMULib's two-space probe */
}

/* Nothing is cached while the mode says so, or while the guest's PC is in chip RAM (that code is
   answered by the Amiga board over the bus: far too slow to translate). */
static inline int jit_nocache(struct M68KState *m68k)
{
    uint32_t m = g_jit_mode;
    if (__builtin_expect(JITMODE_IS_CACHED(m) || m == JITMODE_VERIFY, 1)) return 0;
    if (m == JITMODE_NOCACHE) return 1;
    return BE32((uint32_t)m68k->PC) < 0x00200000u;
}

/* The guest's 68040 / 68060 MMU on this core's own MMU (src/armhf/guest_mmu.c).
   core0 does not publish FEAT2_GUEST_MMU yet - the config menu has no row for it - so the board
   answers in its place: with this at 1 the lever is on and the 68k's own MOVEC to TC is honoured,
   with it at 0 the guest may believe it turned its MMU on and nothing happens (the flat mapping
   every build before this one had). Writable from JTAG, so a running machine can be changed without
   a reflash: it is read wherever the descriptor page is read (feat_desc_apply).
   It is inert until the GUEST enables its MMU: a plain Kickstart boot never writes TC.E, so this
   costs nothing until MMULib (or a 68040.library that does the same) turns it on. */
volatile uint32_t z3660_guest_mmu = 1u;

/* The run-time settings, read from the descriptor page core0 publishes (see z3660_memmap.h: on
   this port that page is not written yet, so the magic fails and every lever keeps the value it
   was built with). Called at boot and on every re-boot. */
static int feat_desc_apply(int at_boot)
{
    volatile uint32_t *dsc = (volatile uint32_t *)(LAUNCH_HEALTH_MIRROR_VA + FEAT_DESC_OFFSET);
    arm_flush_cache((uintptr_t)dsc, 16);
    asm volatile("dsb" ::: "memory");
    uint32_t fmagic = __builtin_bswap32(dsc[0]);
    uint32_t feats  = __builtin_bswap32(dsc[1]);
    uint32_t feats2 = __builtin_bswap32(dsc[2]);
    uint32_t ok     = (fmagic == FEAT_DESC_MAGIC);
    int changed = 0;
#ifdef EMU68_FPU
    {
        int want_off = (ok && (feats & FEAT_FPU_OFF)) ? 1 : 0;
        if (DisableFPU != want_off) { DisableFPU = want_off; changed = 1; }
    }
#endif
#ifdef EMU68_OMMX
    {
        int want_on = (ok && (feats & FEAT_OMMX_DECODE)) ? 1 : 0;
        if (EnableOMMX != want_on) { EnableOMMX = want_on; changed = 1; }
    }
#endif
#ifdef EMU68_CPU040
    {
        int want_model = ok ? ((feats & FEAT_CPU_68060) ? CPUMODEL_68060
                                : ((feats & FEAT_CPU_68040) ? CPUMODEL_68040 : CPUMODEL_68EC020))
                            : EMU68_CPU040_DEFAULT;
        if (CpuModel != want_model) { CpuModel = want_model; changed = 1; }
    }
#endif
#ifdef EMU68_GUEST_MMU
    if (jit_levers_apply_feats2(feats, feats2, ok)) changed = 1;
    /* core0 does not publish the bit yet: the board supplies it here, AFTER jit_levers_apply_feats2.
       It cannot go through the descriptor path: with no valid page (`ok` == 0, magic e3afbbfb on
       this board) every lever is forced off, this one included - measured, and the boot line said
       "lever off" while z3660_guest_mmu was 1. Applied last, this is the board's word. */
    if (jit_gmmu_lever_force(z3660_guest_mmu)) changed = 1;
#else
    if (jit_levers_apply_feats2(feats, feats2, ok)) changed = 1;
#endif

    {
        extern int JitStatsOff;
        kprintf("[%s] FEAT_DESC magic %08x feats %08x -> 68882 %s, OMMX %s%s\n",
                at_boot ? "BOOT" : "REBOOT", fmagic, feats,
                DisableFPU ? "OFF" : "on",
#ifdef EMU68_OMMX
                EnableOMMX ? "ON (decode $FC00-$FFFF)" : "off",
#else
                "not built",
#endif
                (!at_boot && changed) ? " - CHANGED: flushing the JIT" : "");
#ifdef EMU68_CPU040
        kprintf("[%s] CPU personality: %s (model %d), JIT counters %s\n",
                at_boot ? "BOOT" : "REBOOT", CPUMODEL_NAME(CpuModel), CpuModel,
                JitStatsOff ? "OFF" : "on");
#endif
    }
#ifdef EMU68_GUEST_MMU
    kprintf("[%s] Guest MMU (68040/68060 on this core's own MMU): lever %s (z3660_guest_mmu=%u), %s\n",
            at_boot ? "BOOT" : "REBOOT",
            g_gmmu_lever ? "ON" : "off", (unsigned)z3660_guest_mmu,
            g_gmmu_lever ? "honoured when the guest sets TC.E" : "the guest's TC.E is ignored");
#endif
    kprintf("[%s] JIT unit depth: %u m68k insns/unit%s, IPL: edge wake + net every %d unit exits,"
            " loop budget %d passes\n", at_boot ? "BOOT" : "REBOOT",
            (unsigned)Options.M68K_TRANSLATION_DEPTH,
            Options.M68K_TRANSLATION_DEPTH == (uint32_t)EMU68_M68K_INSN_DEPTH ? " (default)" : " (COMPAT)",
            g_ipl_poll_interval * IPL_POLL_NET_MULT,
            (unsigned)g_ipl_poll_interval * (unsigned)M68K_LOOP_BUDGET_PER_POLL);
    kprintf("[%s] CCR optimiser: scan depth %u%s, unit-end clamp %s\n",
            at_boot ? "BOOT" : "REBOOT", (unsigned)Options.M68K_CCR_SCAN_DEPTH,
            Options.M68K_CCR_SCAN_DEPTH == (uint32_t)EMU68_CCR_SCAN_DEPTH ? " (default)"
            : (Options.M68K_CCR_SCAN_DEPTH == 0u ? " - DISABLED (CCRD=0)" : " (CCRD)"),
            EMU68_CCR_BREAK_AT_UNIT_END ? "on" : "OFF");
    return changed;
}

#if (EMU68_BLOCKSPIN != 0) || !defined(EMU68_FAST_DISPATCH)
#define FASTDISPATCH_ALLOWED 0
#else
#define FASTDISPATCH_ALLOWED 1
#endif

#if FASTDISPATCH_ALLOWED
_Static_assert(__builtin_offsetof(struct M68KState, PC) == 76,          "trampoline: PC offset");
_Static_assert(__builtin_offsetof(struct M68KState, MOVE2SR_REQ) == 240,"trampoline: MOVE2SR_REQ offset");
_Static_assert(__builtin_offsetof(struct M68KState, STOP_REQ) == 244,   "trampoline: STOP_REQ offset");
_Static_assert(__builtin_offsetof(struct M68KState, CACR_REQ) == 252,   "trampoline: CACR_REQ offset");
_Static_assert(__builtin_offsetof(struct M68KTranslationUnit, mt_M68kAddress) == 16,  "trampoline: mt_M68kAddress");
_Static_assert(__builtin_offsetof(struct M68KTranslationUnit, mt_ARMEntryPoint) == 64, "trampoline: mt_ARMEntryPoint");
_Static_assert(__builtin_offsetof(struct M68KTranslationUnit, mt_Gen) == 80, "trampoline: mt_Gen");
_Static_assert(sizeof(struct List) == 12, "trampoline: struct List stride");
extern struct List *ICache;
unsigned fast_dispatch_run(void *entry);
asm(
"   .text                                   \n"
"   .align 4                                \n"
"   .global fast_dispatch_run               \n"
"   .type   fast_dispatch_run, %function    \n"
"fast_dispatch_run:                         \n"
"   push    {r4, lr}                        \n"
"   mov     r4, #0                          \n"   /* units run */
".Lfd_run:                                  \n"
"   blx     r0                              \n"   /* the unit; returns here with ctx->PC written */
"   add     r4, r4, #1                      \n"
"   ldr     ip, [fp, #76]                   \n"   /* next PC (native) */
"   cmp     ip, #0                          \n"   /* PC 0: C's reboot logic */
"   beq     .Lfd_ret                        \n"
"   cmn     ip, #2                          \n"   /* 0xFFFFFFFE: RTE is done in C */
"   beq     .Lfd_ret                        \n"
"   ldr     r0, [fp, #240]                  \n"   /* MOVE2SR_REQ */
"   ldr     r1, [fp, #244]                  \n"   /* STOP_REQ    */
"   ldr     r2, [fp, #252]                  \n"   /* CACR_REQ    */
"   orr     r0, r0, r1                      \n"
"   orrs    r0, r0, r2                      \n"
"   bne     .Lfd_ret                        \n"
"   ldr     r2, =ipl_poll_countdown         \n"
"   ldr     r1, [r2]                        \n"
"   subs    r1, r1, #1                      \n"
"   str     r1, [r2]                        \n"
"   ble     .Lfd_ret                        \n"   /* C's turn: IPL poll & the rest */
"   eor     r1, ip, ip, lsr #16             \n"   /* ICache hash, as M68K_FindTranslationUnit */
"   uxth    r1, r1                          \n"
"   ldr     r2, =ICache                     \n"
"   ldr     r2, [r2]                        \n"
"   add     r2, r2, r1, lsl #3              \n"
"   add     r2, r2, r1, lsl #2              \n"   /* &ICache[hash]  (12-byte List) */
"   ldr     r3, [r2]                        \n"   /* lh_Head */
"   ldr     r0, [r3]                        \n"   /* ln_Succ: 0 => list empty (head is the tail sentinel) */
"   cmp     r0, #0                          \n"
"   beq     .Lfd_ret                        \n"
"   ldr     r0, [r3, #16]                   \n"   /* mt_M68kAddress */
"   cmp     r0, ip                          \n"
"   bne     fast_dispatch_nothead_e         \n"
"   ldr     r0, [r3, #80]                   \n"   /* mt_Gen */
"   ldr     r1, =g_guest_gen                \n"
"   ldr     r1, [r1]                        \n"
"   cmp     r0, r1                          \n"
"   bne     fast_dispatch_nothead_e         \n"   /* stale since the last cache-clear */
"   ldr     r0, [r3, #64]                   \n"   /* mt_ARMEntryPoint */
"   b       .Lfd_run                        \n"
".Lfd_ret:                                  \n"
"   mov     r0, r4                          \n"
"   pop     {r4, pc}                        \n"
"   .ltorg                                  \n"
"   .size   fast_dispatch_run, .-fast_dispatch_run \n"
);
asm(
"   .section .r10e_tail_text,\"ax\",%progbits     \n"
"   .align  2                               \n"
"   .global fast_dispatch_nothead_e         \n"
"   .type   fast_dispatch_nothead_e, %function \n"
"fast_dispatch_nothead_e:                   \n"
"   mov     r0, ip                          \n"   /* the PC */
"   bl      r10e_promote                    \n"
"   mov     r0, r4                          \n"   /* as .Lfd_ret: the units run */
"   pop     {r4, pc}                        \n"
"   .ltorg                                  \n"
"   .size   fast_dispatch_nothead_e, .-fast_dispatch_nothead_e \n"
"   .text                                   \n"
);
#endif /* FASTDISPATCH_ALLOWED */

void print_context(struct M68KState *m68k)
{
    printf("\nM68K Context:\n");
    for (int i=0; i < 8; i++) {
        if (i==4) printf("\n");
        printf("    D%d = 0x%08x", i, BE32(m68k->D[i].u32));
    }
    printf("\n");
    for (int i=0; i < 8; i++) {
        if (i==4) printf("\n");
        printf("    A%d = 0x%08x", i, BE32(m68k->A[i].u32));
    }
    printf("\n");
    printf("    PC = 0x%08x    SR = ", BE32((int)m68k->PC));
    uint16_t sr = BE16(m68k->SR);
    printf("%c%c%c%c%c\n",
           (sr & SR_X) ? 'X' : '.', (sr & SR_N) ? 'N' : '.',
           (sr & SR_Z) ? 'Z' : '.', (sr & SR_V) ? 'V' : '.', (sr & SR_C) ? 'C' : '.');
    printf("    USP= 0x%08x    MSP= 0x%08x    ISP= 0x%08x\n",
           BE32(m68k->USP.u32), BE32(m68k->MSP.u32), BE32(m68k->ISP.u32));
}

/* armhf-port: glue.c defines __m68k_state and M68K_SetStatePtr. */
extern void M68K_SetStatePtr(struct M68KState *s);

void start_emu(void *addr)
{
    register struct M68KState * m68k asm("fp");
    struct M68KState __m68k;
    M68K_SetStatePtr(&__m68k);          /* must be before M68K_InitializeCache() */
#ifndef EMU68_FPU
    { extern int DisableFPU; DisableFPU = 1; }
#endif
    feat_desc_apply(1);
    bootprog(0xB0070010);
    M68K_InitializeCache();
    bootprog(0xB0070011);

    void (*arm_code)();
    int      trace_step = 0;
    uint32_t trace_pc   = 0;
    struct M68KTranslationUnit * unit = (void*)0;

    asm volatile ("mov %0, %1":"=r"(m68k):"r"(&__m68k));

    bzero(&__m68k, sizeof(__m68k));
    jit_levers_reset(m68k);
    m68k->A[7].u32 = BE32(g_rom_ssp ? g_rom_ssp : (uint32_t)M68K_BOOT_SSP_DEFAULT);
    m68k->PC = BE32((uint32_t)addr);

    print_context(m68k);

    m68k->A[7].u32 = BE32(BE32(m68k->A[7].u32) - 4);
    *(uint32_t*)(BE32(m68k->A[7].u32)) = 0;

    m68k->SR = BE16(SR_S);
    m68k->ISP.u32 = m68k->A[7].u32;

    /* JIT disassembler: armed for ONE unit only, the one that translates the driver's register
       access. The question it answers is whether the bank's three branches land where they must:
       the guard's `blo` into the gate block, the `b` that steps over the faulting access, and the
       `b` that steps over the gate on the memory path. A single unit is ~100 lines, not the 20 KB
       of a whole-boot dump. Guarded by Z3660_BANK_DUMP so a normal build stays quiet. */
#if defined(Z3660_BANK_DUMP)
    m68k->DBG_CTRL   = 5u;               /* level 1 + ARM words */
    m68k->DBG_ADDRLO = Z3660_BANK_DUMP_LO;
    m68k->DBG_ADDRHI = Z3660_BANK_DUMP_HI;
#endif
    printf("[JIT] Let it go...\n");

    __asm__ __volatile__("mcr p15, 0, %0, c7, c5, 0" :: "r"(0));   /* ICIALLU */
    __asm__ __volatile__("mcr p15, 0, %0, c7, c5, 6" :: "r"(0));   /* BPIALL  */
    __asm__ __volatile__("mcr p15, 0, %0, c7, c10, 4" :: "r"(0));  /* DSB     */
    __asm__ __volatile__("isb");

    /* The heartbeat starts HERE and not a line earlier. Starting it up in the boot path hung the
       port dead: the log stopped at "[ICache] Setting up LRU", before the m68k was ever mentioned,
       because the first 50 ms tick landed inside the JIT pool / temporary code setup. At the loop's
       door the caches are coherent and the pipeline is clean, so the interrupt can only ever land
       between emulated instructions - which is the point. It is the only witness that needs no
       Amiga line and no cooperation from the guest: it says the ARM is still taking interrupts,
       where the guest is, and whether the port's own data is still intact. */
    {
        extern void z3660_timer_start_early(void);
        z3660_timer_start_early();
    }
    bootprog(0xB0070012);

    ipl_poll_countdown = 0;             /* 0 -> poll on the first iteration (the fast dispatcher shares it) */
    uint32_t jit_health = 0;
    int dbg_wedge_done = 0;
    int first_dispatch = 1;

#if 1 /* Z3660_EXC_DUMP: always on - the build must not depend on -D flags */
    /* First thing in the loop, before any boot path can clear the page: what the LAST boot left. */
    z3660_diag_ring_print();
#endif

    do {
        ++jit_health;
        { static uint32_t hb_pub = 0xffffffffu, hb_early = 0;
          if ((!hb_early && jit_health >= 0x400u) || (jit_health >> 20) != hb_pub) {
              hb_early = 1; hb_pub = jit_health >> 20;
              bootprog(0xB0080000u | (hb_pub & 0x0000FFFFu));
          } }

        /* PC 0 means "the guest asked for a reset" (or the RTE refused a frame): start again from
           the ROM vector, exactly like the real CPU would after a reset. */
        /* NOTE: unreachable for the PC==0 case - the do/while below exits on exactly that value.
           Kept for the reset-request path that goes through it, but the exit dump that reports
           WHO jumped to 0 is the [JIT:EXIT] block after the loop. */
        if (__builtin_expect((uint32_t)m68k->PC == 0, 0)) {
            bootprog(0xB00E0002u);
#if 1 /* Z3660_EXC_DUMP: always on - the build must not depend on -D flags */
            /* This path used to restart the guest in complete silence, and that is why a
               "PC=0 + SR=....." dump could never be attributed: the RTE always says why it
               gave up, and the dispatch loop never did. Print WHO got here - the previous
               dispatch PC is the code that ran before the jump - and the state it left. */
            {
                static uint32_t resets = 0;
                if (resets++ < 8)
                    kprintf("[JIT:RESET] PC==0 at A7=%08x SR=%04x prevPC=%08x (reset #%u, restarting "
                            "from the ROM vector)\n",
                            (unsigned)BE32(m68k->A[7].u32), (unsigned)BE16(m68k->SR),
                            (unsigned)g_dispatch_prev, (unsigned)resets);
            }
            z3660_diag_print();      /* what the mailbox holds before the guest starts over */
#endif
            uint32_t rpc0 = BE32(*(volatile uint32_t *)(uintptr_t)(ROM_RESET_VECTOR + 4));
            m68k->SR  = BE16((uint16_t)0x2700);
            m68k->VBR = 0;
            m68k->A[7].u32 = BE32(g_rom_ssp ? g_rom_ssp : (uint32_t)M68K_BOOT_SSP_DEFAULT);
            m68k->PC  = BE32(rpc0);
            last_PC = 0xffffffff;
        }
        if (__builtin_expect(m68k->STOP_REQ != 0, 0)) {
            ipl_poll_countdown = 0;      /* poll the chipset IPL every pass */
            last_PC = 0xffffffff;        /* fresh dispatch on wake           */
            goto stop_idle_poll;
        }

        trace_step = (BE16(m68k->SR) & SR_T1) != 0;
        trace_pc   = BE32((uint32_t)m68k->PC);
        /* Breadcrumb for the bus-error report: the unit that ran LAST, i.e. the code that made the
           jump which led here. The current PC is already the new one when the JIT translates it, so
           on "bus error at X (m68k PC=X)" the address alone cannot say who jumped to X. */
        g_dispatch_prev = g_dispatch_pc;
        g_dispatch_pc = (uint32_t)m68k->PC;
        /* Progress probe. "stuck at 00f80162" was always the ROM checksum loop, which is a normal
           inner loop, not a hang; the guest never sits on ONE PC long enough for a per-PC watchdog,
           so the question is really "where does it spend its time and does it get anywhere".
           Every Z3660_PROGRESS_EVERY dispatches, print where it is and how many distinct PCs have
           been seen since the last report. A frozen count = a closed loop; a growing one = progress. */
#if defined(Z3660_GATE_TRACE)
        {
            static uint32_t pr_n = 0, pr_reports = 0, pr_unique = 0, pr_last = 0xFFFFFFFFu;
            if (pr_reports < 24u) {
                if (g_dispatch_pc != pr_last) { pr_last = g_dispatch_pc; pr_unique++; }
                if (++pr_n == 500000u) {
                    pr_n = 0;
                    pr_reports++;
                    kprintf("[JIT:PROG] #%u pc=%08x SR=%04x unique=%u A7=%08x prev=%08x\n",
                            (unsigned)pr_reports, (unsigned)g_dispatch_pc, (unsigned)BE16(m68k->SR),
                            (unsigned)pr_unique, (unsigned)BE32(m68k->A[7].u32),
                            (unsigned)g_dispatch_prev);
                    pr_unique = 0;
                }
            }
        }
#endif
        /* Watchdog: the heartbeat above spends its whole budget in the first few thousand
           instructions (the ROM checksum loop alone is thousands of dispatches per pass), so by
           the time the guest actually stops making progress there is nothing left to print. This
           fires on DISPATCHES - not on time - and once the guest has been on one PC long enough to
           be genuinely stuck, dumps everything that matters, including the gate counters. */
        {
            static uint32_t wd_pc = 0, wd_same = 0, wd_done = 0;
            if (!wd_done) {
                if (g_dispatch_pc == wd_pc) {
                    if (++wd_same == 200000u) {
                        wd_done = 1;
                        kprintf("[JIT:HANG] %u dispatches on the same PC %08x SR=%04x\n",
                                (unsigned)wd_same, (unsigned)g_dispatch_pc, (unsigned)BE16(m68k->SR));
                        kprintf("[JIT:HANG] prev dispatched %08x, A7=%08x USP=%08x\n",
                                (unsigned)g_dispatch_prev,
                                (unsigned)BE32(m68k->A[7].u32), (unsigned)BE32(m68k->USP.u32));
#if defined(Z3660_GATE_TRACE)
                        {
                            volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)Z3660_DIAG_RESERVE_VA;
                            uint32_t n = g[12], i, first = (n > 8u) ? (n - 8u) : 0u;
                            kprintf("[JIT:GATE] hang: calls=%u stage=%u addr=%08x sp=%08x value=%08x\n",
                                    (unsigned)n, (unsigned)g[8], (unsigned)g[9], (unsigned)g[10], (unsigned)g[11]);
                            for (i = first; i < n; i++) {
                                uint32_t slot = (i & 7u) * 2u;
                                kprintf("[JIT:GATE] #%u off=%08x val=%08x\n", (unsigned)i,
                                        (unsigned)g[20 + slot], (unsigned)g[21 + slot]);
                            }
                        }
#endif
                    }
                } else {
                    wd_pc = g_dispatch_pc;
                    wd_same = 0;
                }
            }
        }
        /* The old per-PC heartbeat lived here. It is gone: [JIT:PROG] above reports the same thing
           without burning its budget in the ROM checksum loop, and [JIT:HANG] still catches a real
           single-PC spin. Keeping all three flooded the console and hid the tail of the log. */
        if (!trace_step && !jit_nocache(m68k) && last_PC != (uint32_t)m68k->PC) {
            if (__builtin_expect((uint32_t)m68k->PC == 0xFFFFFFFFu && !dbg_wedge_done, 0)) {
                dbg_wedge_done = 1;
                bootprog(0xB00DEAD0u);
                for (;;) asm volatile("wfe");
            }
            {
                uint16_t *pc_ptr = (uint16_t *)(BE32((uint32_t)m68k->PC));
                unit = M68K_GetTranslationUnit(pc_ptr);
                if (jit_dispatch_verifies((uint32_t)pc_ptr) && unit) {
                    if (M68K_VerifyUnit(unit) == NULL) {
                        unit = M68K_GetTranslationUnit(pc_ptr);   /* stale -> re-translate fresh */
                    }
                }
            }
            last_PC = (uint32_t)m68k->PC;
        }
        if (__builtin_expect(trace_step, 0)) {
            uint32_t saved_depth = Options.M68K_TRANSLATION_DEPTH;
            Options.M68K_TRANSLATION_DEPTH = 1;
            g_trace_step = 1;
            *(void**)(&arm_code) = M68K_TranslateNoCache((uint16_t *)(uintptr_t)BE32((uint32_t)m68k->PC));
            g_trace_step = 0;
            Options.M68K_TRANSLATION_DEPTH = saved_depth;
            m68k->EXC_TAKEN = 0;
            last_PC = 0xffffffff;
        } else if (__builtin_expect(jit_nocache(m68k), 0)) {
            *(void**)(&arm_code) = M68K_TranslateNoCache((uint16_t *)(uintptr_t)BE32((uint32_t)m68k->PC));
            last_PC = 0xffffffff;      /* nothing is cached, so never claim a hit */
        } else {
            *(void**)(&arm_code) = unit->mt_ARMEntryPoint;
        }
        if (__builtin_expect(first_dispatch, 0))
            bootprog(0xB0070013);

        m68k->LOOP_BUDGET = (uint32_t)g_ipl_poll_interval * M68K_LOOP_BUDGET_PER_POLL;
        /* Last unit entering the translator, printed BEFORE it runs. arm_code()/fast_dispatch_run()
           do not return when the guest wedges inside a translated block, so the log simply stops
           and nothing says which unit it was. This is the only place that can record it. Gated to
           the boot window and capped, because it is one line per dispatch otherwise. */
#if defined(Z3660_GATE_TRACE)
        {
            static uint32_t lu_n = 0, lu_last = 0;
            if (lu_n < 0u && g_dispatch_pc != lu_last && g_dispatch_pc >= 0x00E00000u) {
                lu_last = g_dispatch_pc;
                lu_n++;
                kprintf("[JIT:UNIT] enter %08x\n", (unsigned)g_dispatch_pc);
            }
        }
#endif
        /* Once the guest is seen spinning in the extended ROM, dump what is actually there. The
           extended kickstart is a file on the SD card (core0 reports 0xAC bytes), so its contents
           cannot be read from this side any other way. Cheap, bounded, and printed once. */
#if defined(Z3660_GATE_TRACE)
        {
            static uint32_t loop_count = 0, loop_dumped = 0;
            if (!loop_dumped && g_dispatch_pc >= 0x00F00000u && g_dispatch_pc < 0x00F00100u) {
                if (++loop_count == 4096u) {
                    loop_dumped = 1;
                    uint32_t a;
                    kprintf("[JIT:EXT] the guest is looping in the extended ROM; contents at $F00000:\n");
                    for (a = 0x00F00000u; a < 0x00F000B0u; a += 16u)
                        kprintf("[JIT:EXT] %08x: %04x %04x %04x %04x %04x %04x %04x %04x\n",
                                (unsigned)a,
                                (unsigned)guest_read_16(a + 0), (unsigned)guest_read_16(a + 2),
                                (unsigned)guest_read_16(a + 4), (unsigned)guest_read_16(a + 6),
                                (unsigned)guest_read_16(a + 8), (unsigned)guest_read_16(a + 10),
                                (unsigned)guest_read_16(a + 12), (unsigned)guest_read_16(a + 14));
                }
            }
        }
#endif
        /* Everything after the kick060 bars is unobserved: the old heartbeat spent its budget in
           the ROM checksum long before. Log every dispatch that is NOT the bars loop once the guest
           has reached the extended ROM, capped, so the first PC after `jmp (a5)` is visible. */
#if defined(Z3660_GATE_TRACE)
        {
            static uint32_t af_n = 0, reached = 0;
            if (!reached && g_dispatch_pc >= 0x00F00000u && g_dispatch_pc < 0x00F00100u)
                reached = 1;
            if (reached && af_n < 60u &&
                (g_dispatch_pc < 0x00F00090u || g_dispatch_pc > 0x00F000AAu)) {
                af_n++;
                kprintf("[JIT:AFTER] %08x SR=%04x a5=%08x\n", (unsigned)g_dispatch_pc,
                        (unsigned)BE16(m68k->SR), (unsigned)BE32(m68k->A[5].u32));
            }
        }
#endif
#if defined(Z3660_GATE_TRACE)
        {
            static uint32_t samp_n = 0, samp_reports = 0;
            if (samp_reports < 40u && g_dispatch_pc >= 0x00F00090u && g_dispatch_pc <= 0x00F000AAu) {
                samp_n++;
                if (samp_reports < 40u && (samp_n & 15u) == 0u) {
                    samp_reports++;
                    kprintf("[JIT:DBF] #%u pc=%08x d0=%08x d1=%08x a5=%08x sp=%08x\n",
                            (unsigned)samp_reports, (unsigned)g_dispatch_pc,
                            (unsigned)BE32(m68k->D[0].u32), (unsigned)BE32(m68k->D[1].u32),
                            (unsigned)BE32(m68k->A[5].u32), (unsigned)BE32(m68k->A[7].u32));
                }
            }
        }
#endif
#if FASTDISPATCH_ALLOWED
        if (__builtin_expect(!trace_step && g_guest_smc_announce && JITMODE_IS_CACHED(g_jit_mode) && g_block_spin == 0, 1)) {
            unsigned ran = fast_dispatch_run(*(void **)(&arm_code));
            jit_health += ran - 1u;
        } else
#endif
        arm_code(m68k);
stop_idle_poll: ;                       /* STOP: dispatch skipped, polling continues */

        if (__builtin_expect(first_dispatch, 0)) {
            first_dispatch = 0;
            bootprog(0xB0070015);
        }

        if (__builtin_expect((uint32_t)m68k->PC == 0, 0)) {
            bootprog(0xB00E0001u);
            uint32_t rpc0 = BE32(*(volatile uint32_t *)(uintptr_t)(ROM_RESET_VECTOR + 4));
            m68k->SR  = BE16((uint16_t)0x2700);
            m68k->VBR = 0;
            m68k->A[7].u32 = BE32(g_rom_ssp ? g_rom_ssp : (uint32_t)M68K_BOOT_SSP_DEFAULT);
            m68k->PC  = BE32(rpc0);
            last_PC = 0xffffffff;
            continue;
        }
        if (BE32((uint32_t)m68k->PC) == 0xFFFFFFFE) {
            m68k_do_rte(m68k);
            last_PC = 0xffffffff;
            /* Do NOT poll in this same iteration. This loop dispatches one unit at the top and polls
               at the bottom, so with countdown 0 the poll lands on the very boundary the RTE just
               returned to - before the returned-to instruction has run. A pending level above the
               restored mask is then delivered again with a byte-identical frame (same pc, same sr,
               same sp) for ever, and the guest executes nothing at all: measured with the Kickstart
               parked on the mask-lowering `movew #$2000,%sr` at $f81550 and IPL=3 handed to it over
               and over, its handler never reaching the point where it acknowledges the VBLANK - so
               the request never clears and the loop is self-sustaining. A real 68000/020 does not
               recognise a pending interrupt until the instruction after a mask-lowering RTE has
               executed, and both reference engines do the same by construction (Musashi's
               m68k_set_sr -> m68ki_check_interrupts runs with the pc already advanced; UAE turns
               SPCFLAG_DOINT into SPCFLAG_INT one loop iteration later). 2 = skip the poll now, so
               the next unit exit polls with at least one instruction behind it.
               The edge wake must not bypass this rule: PINT is dropped here, because the level
               itself is still latched in INTREQ and the next edge or the periodic poll brings it
               back - with one instruction executed first, which is the whole point. */
            ipl_poll_countdown = 2;
            m68k->PINT = 0;
        }
        if (m68k->MOVE2SR_REQ) {
            m68k_do_move_to_sr(m68k);
            last_PC = 0xffffffff;
            ipl_poll_countdown = 2;   /* same rule: what follows MOVE to SR runs before the poll */
            m68k->PINT = 0;
        }
        if (m68k->CACR_REQ) {
            if (m68k_service_ctl_req(m68k))
                last_PC = 0xffffffff;
        }
        if (__builtin_expect(trace_step, 0)) {
            if (!m68k->EXC_TAKEN) {
                if (m68k->STOP_REQ) m68k->STOP_REQ = 0;
                m68k_do_trace(m68k, trace_pc);
            }
            m68k->EXC_TAKEN = 0;
            trace_step = 0;
            last_PC = 0xffffffff;
        }
        if (m68k->PC != 0 && (--ipl_poll_countdown <= 0 || m68k->PINT != 0)) {
            /* Any pending IPL edge makes this poll happen NOW instead of at the end of the
               countdown: the GPIO ISR sets PINT and zeroes the countdown on every edge of the
               Amiga's IPL lines. Consume the flag before reading the level, so an edge that lands
               while this block runs is not lost - it just causes the next poll. */
            m68k->PINT = 0;
            ipl_poll_countdown = g_ipl_poll_interval * IPL_POLL_NET_MULT;
            g_poll_count++;

            /* Interrupt accounting. Spaced by guest time (level 3 is VERTB at 50 Hz), and it must
               not spend itself in AmigaOS: two lines at boot to see the poll rate, then one every
               5 s ONLY while level 4 is actually being delivered - which is exactly the demo
               window that a cap-by-count never reached. */
            {
                extern uint32_t z3660_ipl_edges(void);
                static uint32_t acct_next = 50u, acct_boot = 0, acct_l4 = 0;

                /* How fast do VERTB and the audio interrupts really arrive? This is the one number
                   nothing has ever measured: the l3 column below advances by exactly 250 because
                   that IS the print step, so it cannot tell 49.92 Hz from 50.00 Hz - and a rate
                   error of a few tenths of a percent is the only failure that makes a demo's music
                   drift away while its video keeps time (Paula's clock cannot be wrong; the guest's
                   reference can). Counted against PMCCNTR and accumulated in 64 bits, so the mean
                   over a session resolves thousandths of a hertz. Sampled every 64 VBLANKs
                   (~1.3 s) because PMCCNTR wraps every 4 s at 1 GHz. */
                {
                    static uint32_t cyc0, vbl0, l40, hz, samp;
                    static uint64_t cyc_tot;
                    static uint32_t vbl_tot, l4_tot;
                    static uint32_t hk[32], hc[32], hn, vseen;
                    /* One PC sample per VBLANK. Cheap (a compare against the VBLANK count, then a
                       short linear scan) and the only thing that can say where a frame's time goes
                       when the mailbox is only 8% of it. */
                    if (g_int_lvl[3] != vseen) {
                        uint32_t k, i;
                        vseen = g_int_lvl[3];
                        k = (uint32_t)m68k->PC >> 4;
                        for (i = 0; i < hn; i++)
                            if (hk[i] == k) { hc[i]++; break; }
                        if (i == hn && hn < 32u) { hk[hn] = k; hc[hn] = 1; hn++; }
                    }
                    if (g_int_lvl[3] - vbl0 >= 64u) {
                        uint32_t c, d;
                        asm volatile("isb\n\tmrc p15, 0, %0, c9, c13, 0" : "=r"(c) :: "memory");
                        d = c - cyc0;
                        if (d != 0u && d < 0xF0000000u) {      /* 0: PMCCNTR off; huge: first sample */
                            if (hz == 0u)
                                hz = z3660_arm_pll_hz();
                            cyc_tot += d;
                            vbl_tot += g_int_lvl[3] - vbl0;
                            l4_tot  += g_int_lvl[4] - l40;
                            samp++;
                        }
                        /* Resync either way: a window that had to be skipped is dropped whole, so
                           both sides of the ratio lose it and the mean stays honest - while a stale
                           baseline would poison every later sample. */
                        cyc0 = c;
                        vbl0 = g_int_lvl[3];
                        l40  = g_int_lvl[4];
                    }
                    if (g_int_lvl[3] >= acct_next) {
                        uint32_t audio = (g_int_lvl[4] != acct_l4);
                        acct_l4 = g_int_lvl[4];
                        acct_next = g_int_lvl[3] + (acct_boot < 2u ? 50u : 250u);
                        if (acct_boot < 2u || audio) {
                            if (acct_boot < 2u)
                                acct_boot++;
                            kprintf("[Z3660:IRQ] polls=%u edges=%u l1=%u l2=%u l3=%u l4=%u l5=%u l6=%u l7=%u\n",
                                    (unsigned)g_poll_count, (unsigned)z3660_ipl_edges(),
                                    (unsigned)g_int_lvl[1], (unsigned)g_int_lvl[2], (unsigned)g_int_lvl[3],
                                    (unsigned)g_int_lvl[4], (unsigned)g_int_lvl[5], (unsigned)g_int_lvl[6],
                                    (unsigned)g_int_lvl[7]);
                            if (cyc_tot != 0u && hz != 0u) {
                                uint64_t vm = (uint64_t)vbl_tot * hz * 1000u / cyc_tot;
                                uint64_t am = (uint64_t)l4_tot  * hz * 1000u / cyc_tot;
                                kprintf("[Z3660:RATE] vbl %u.%03u Hz, l4 %u.%03u Hz (%u samples, %u VBLANKs)\n",
                                        (unsigned)(vm / 1000u), (unsigned)(vm % 1000u),
                                        (unsigned)(am / 1000u), (unsigned)(am % 1000u),
                                        (unsigned)samp, (unsigned)vbl_tot);
                            }
                        }
                        /* WHERE is the guest? One sample per VBLANK into 16-byte PC buckets. The
                           mailbox accounts for 8% of a frame, so the other 92% can only be found by
                           looking at the PC: a wait loop inside the driver, a ROM routine, or the
                           demo's own code each look completely different here. Printed on EVERY
                           window, not only when level 4 moved - a Warp3D demo has no audio interrupt
                           at all, which is exactly how the first version of this line never
                           appeared. Counts are halved after each print so the picture follows the
                           phase the machine is in instead of filling up with boot noise. */
                        {
                            uint32_t best[4] = {0,0,0,0}, bn[4] = {0,0,0,0};
                            uint32_t tot = 0, i, j;
                            for (i = 0; i < hn; i++) tot += hc[i];
                            for (i = 0; i < 4u; i++) {
                                uint32_t m = 0, mi = 32u;
                                for (j = 0; j < hn; j++) {
                                    uint32_t used = 0, q;
                                    for (q = 0; q < i; q++) if (best[q] == j) used = 1;
                                    if (!used && hc[j] > m) { m = hc[j]; mi = j; }
                                }
                                if (mi < 32u) { best[i] = mi; bn[i] = m; }
                            }
                            if (tot != 0u) {
                                kprintf("[Z3660:PC] %u samples:", (unsigned)tot);
                                for (i = 0; i < 4u && bn[i]; i++)
                                    kprintf(" %08x=%u%%", (unsigned)(hk[best[i]] << 4),
                                            (unsigned)((bn[i] * 100u) / tot));
                                kprintf("\n");
                                /* If one bucket owns the window, the guest is waiting somewhere. Show
                                   what is there: a btst on a custom chip, a tst.l on a flag in RAM or
                                   a dbne each mean a completely different wait, and the bytes are the
                                   only way to tell them apart. Best effort through the port's own
                                   reader, once per window. */
                                /* What the guest reads from the card while it waits, and what came
                                   back. Reading the guest's own RAM from here is not possible without
                                   the bus (ps_read_16 would fault it), so the interesting side is the
                                   card's. */
                                if (bn[0] * 100u >= 90u * tot) {
                                    extern volatile uint32_t g_rtg_rd_ring[16], g_rtg_rd_n;
                                    uint32_t q, n8 = g_rtg_rd_n;
                                    kprintf("[Z3660:PC]  card reads:");
                                    for (q = 8u; q; q--) {
                                        uint32_t e = g_rtg_rd_ring[(n8 - q) & 15u];
                                        kprintf(" %04x=%04x", (unsigned)(e >> 16), (unsigned)(e & 0xFFFFu));
                                    }
                                    kprintf("\n");
                                }
                            }
                            for (i = 0; i < hn; ) {
                                hc[i] >>= 1;
                                if (hc[i] == 0u) {
                                    hn--;
                                    hk[i] = hk[hn];
                                    hc[i] = hc[hn];
                                } else
                                    i++;
                            }
                        }
                    }
                }
            }

            {
                static int peek_throttle = 0;
                if (++peek_throttle >= 32) {
                    peek_throttle = 0;
                    {
                        extern volatile uint32_t g_guest_reset_pulsed;
                        if (g_guest_reset_pulsed) {
                            g_guest_reset_pulsed = 0;
                            z3660_boards_reset();
                        }
                    }
                    if (jit_levers_host_tick())
                        last_PC = 0xffffffffu;
                    {
                        static uint32_t clk_tick;
                        if (((++clk_tick) & 0xFFFFu) == 0u)
                            z3660_cpu_clock_refresh();
                    }
                }
            }

            int level = chipset_pending_ipl();
#ifdef EMU68_GUEST_MMU
            /* The guest MMU, and only when the guest has actually switched it on (TC.E): a quiet
               line means the guest did not, or the counters stopped - which is the answer either
               way. Same counters gmmu_publish leaves in the mirror at GMMU_STATS_OFFSET. */
            {
                extern volatile uint32_t g_gmmu_active;
                extern struct gmmu_stat g_gmmu_stat;
                static uint32_t g_tick, g_seen;
                /* Off unless asked for. The counters are mirrored at GMMU_STATS_OFFSET and core0 reads
                   them there; this line is a bring-up instrument and there is no rate at which it is
                   welcome on a running Workbench - 120 characters over a 115200 UART is ~10 ms, and
                   a guest that touches memory constantly moves a counter every few microseconds.
                   Set g_gmmu_trace to 1 (JTAG) to have it back, once per 8192 loop passes. */
                extern volatile uint32_t g_gmmu_trace;
                if (g_gmmu_trace && g_gmmu_active && ((++g_tick & 0x1FFFu) == 0u)) {
                    uint32_t now = g_gmmu_stat.fills + g_gmmu_stat.faults + g_gmmu_stat.ptest
                                 + g_gmmu_stat.passthru + g_gmmu_stat.unmapped + g_gmmu_stat.resets;
                    if (now != g_seen) {
                        g_seen = now;
                        kprintf("[GMMU] live: tc=%04x splits=%u fills=%u faults=%u fetch=%u ptest=%u "
                                "pass=%u unmapped=%u unsup=%u wprot=%u resets=%u\n",
                                (unsigned)g_gmmu_stat.last_tc, (unsigned)g_gmmu_stat.space_sw,
                                (unsigned)g_gmmu_stat.fills, (unsigned)g_gmmu_stat.faults,
                                (unsigned)g_gmmu_stat.ifaults, (unsigned)g_gmmu_stat.ptest,
                                (unsigned)g_gmmu_stat.passthru, (unsigned)g_gmmu_stat.unmapped,
                                (unsigned)g_gmmu_stat.unsupported, (unsigned)g_gmmu_stat.wprot,
                                (unsigned)g_gmmu_stat.resets);
                    }
                }
            }
#endif
            /* Heartbeat. The traces above are all capped ([JIT:INT] at 4, [JIT:OB] at 24), so a
               log that simply stops says nothing about whether the guest is stuck or just quiet.
               This one prints the guest's own PC and SR from the emulator loop, capped so it
               cannot flood: if the PC moves, the guest is running; if it never appears, the
               emulator loop is not being reached at all. */
            {
                static uint32_t hb_tick = 0, hb_prints = 0;
                if (((++hb_tick) & 0xFFFu) == 0u && hb_prints < 0) {
                    hb_prints++;
                    /* The counters that used to be here read garbage (they even decreased - the
                       address they were read from belongs to core0's side of the OCM and what came
                       back was not what we wrote). What matters instead: the Kickstart polls CIA-A
                       port A waiting for a bit to change, so print the last byte read from it. If
                       it never changes, that is the wait the guest is stuck in. */
                    extern volatile uint32_t g_last_cia_a, g_int_count, g_last_int_pc;
                    /* ireq/iena are the live INTREQ/INTENA registers read over the bus (bit 14 is
                       VERTB). If the request is still standing at the heartbeat the guest is not
                       acknowledging it; if it is clear while the port still reports an IPL, the
                       level is coming from somewhere else. ints/last say whether the pc handed to
                       the guest moves or is the same one over and over. */
                    uint32_t ireq = ps_read_16(0x00dff01eu);
                    uint32_t iena = ps_read_16(0x00dff01cu);
                    kprintf("[JIT:HB] PC=%08x SR=%04x IPL=%d ciaA=%08x ints=%u last=%08x ireq=%04x iena=%04x\n",
                            BE32(m68k->PC), BE16(m68k->SR), level, g_last_cia_a,
                            g_int_count, g_last_int_pc, ireq, iena);
                }
            }
            /* Armed-only watchdog. With the traces on, the cheapest question there is: is the
               emulator loop still passing at all, and if so, where is the guest? The 4096-pass
               heartbeat is far too slow to answer that over a window the size of a few board
               accesses - and a guest sitting inside a JIT-closed inner loop never comes back here,
               which is exactly what the absence of every other line would look like. */
            g_guest_pc_live = BE32(m68k->PC);   /* one store per pass, for the interrupt handler */
            /* 68k exception log. The JIT itself writes {format<<12|vector, m68k PC, SR} into
               Z3660_EXC_LOG_VA at the moment it pushes the frame (M68k_Exception.c), because
               EXC_TAKEN is sticky and a poll from here arrives after the handler has already run:
               measured, the frame read back as SR=0800 PC=33080000 out of an epilogue.

               The frame word names the failure outright - vector 2 bus error, 3 address error,
               4 illegal instruction, 5 divide by zero, 7 trap, 8 privilege violation, 10 line-A,
               11 line-F - which is exactly what a Guru Meditation reports on screen. A guest that
               faults keeps running, so this is the only trace that fires. */
            {
                extern volatile uint32_t g_trace_armed;
                static uint32_t last_fv = 0xFFFFFFFFu, exc_prints = 0, poll_tick = 0;
                if (((++poll_tick) & 0x3Fu) == 0u) {          /* ~every 64 passes: 3 DDR reads */
                    volatile uint32_t *log =
                        (volatile uint32_t *)(uintptr_t)Z3660_EXC_LOG_VA;
                    /* m[0] is the MAGIC ("EXC1" = 0x45584331), m[1] is format<<12|vector and the
                       ring starts at m[6] as [count, fmt|vec, pc, sr] quadruplets. The old code read
                       m[0] as if it were the frame word, so every boot printed
                       "vector 0 (format 0) ... handler=<PC of the moment>" as soon as the magic was
                       there - a false positive that sent this investigation after the wrong thing
                       (it was never a vector-0 exception). Read m[1], and only when the magic is set. */
                    uint32_t magic = log[0];
                    uint32_t fv = (magic == 0x45584331u) ? log[1] : 0u;
                    if (fv != last_fv) {
                        last_fv = fv;
                        if (exc_prints < 32) {
                            exc_prints++;
                            kprintf("[JIT:EXC] vector %u (format %u) at m68k PC=%08x SR=%04x\n",
                                    (unsigned)(fv & 0xFFFu), (unsigned)(fv >> 12),
                                    (unsigned)log[2], (unsigned)(log[3] & 0xFFFFu));
                            /* The ring: [count, fmt|vec, pc, sr] x8 starting at m[6]. Printed once
                               when the magic appears, so every exception this boot raised is named
                               with its vector and its PC instead of being guessed from the handler. */
                            {
                                static uint32_t ring_done = 0;
                                if (!ring_done) {
                                    ring_done = 1;
                                    for (unsigned i = 0; i < 8u; i++) {
                                        uint32_t *e = (uint32_t *)&log[6 + i * 4];
                                        uint32_t c = e[0], v = e[1];
                                        if (!c) continue;
                                        kprintf("[JIT:EXC] #%u vec=%u fmt=%u PC=%08x SR=%04x\n",
                                                (unsigned)c, (unsigned)(v & 0xFFFu),
                                                (unsigned)(v >> 12), (unsigned)e[2],
                                                (unsigned)(e[3] & 0xFFFFu));
                                    }
                                }
                            }
                        }
                    }
#if 1 /* Z3660_EXC_DUMP: always on - the build must not depend on -D flags */
                    /* The refused RTE frame (see m68k_do_rte) and the vector trace live in the
                       diagnostics mailbox and are printed by the boot summary (z3660_diag_print),
                       not here: a UART line in the middle of this loop is what kept getting lost on
                       the console shared with core 0. */
#endif
                }
            }
            {
                extern volatile uint32_t g_trace_armed;
                static uint32_t live_tick = 0, live_prints = 0;
                /* Never capped, and one line every 1024 passes: this is the witness that does not depend on any
               interrupt being delivered at all. The A9 timer stops being delivered part-way through the
               boot (see the ISR), so "the heartbeat went quiet" cannot be told apart from "the loop
               stopped passing" - and those are two very different machines. This line tells them
               apart by itself: if it keeps coming, the port is alive and the guest is simply slow. */
            if (g_trace_armed && ((++live_tick) & 0x3FFu) == 0u) {
                    extern uint32_t z3660_gpio_status(void);
                    extern void z3660_gic_state(uint32_t id, uint32_t *o);
                    uint32_t gic[7];
                    live_prints++;
                    /* gpio= is the raw status register of the GPIO block: bits set mean the Amiga's
                       IPL lines (or the reset line) have produced an edge that the block latched. If
                       it stays zero the lines are not moving at all; if it is set while ipl_irqs
                       stays zero, the edge is there and the interrupt never reaches this core. Two
                       very different bugs that look identical in every log so far. */
                    z3660_gic_state(52u, gic);   /* 52 = the GPIO's SPI */
                    kprintf("[Z3660:ALIVE] loop pass %u: PC=%08x SR=%04x IPL=%d sts=%08x "
                            "spi52[pend=%u en=%u tgt=%08x prio=%08x cfr=%u pmr=%02x cicr=%u]\n",
                            live_tick, BE32(m68k->PC), BE16(m68k->SR), level,
                            (unsigned)z3660_gpio_status(),
                            (unsigned)((gic[0] >> 20) & 1u), (unsigned)((gic[1] >> 20) & 1u),
                            (unsigned)gic[2], (unsigned)gic[3], (unsigned)gic[6],
                            (unsigned)(gic[4] & 0xFFu), (unsigned)(gic[5] & 1u));
                }
            }
            /* Safety net: if the guest is still pinned to the instruction the livelock used to park
               it on, print that instruction (read straight from the ROM in DDR). The whole diagnosis
               rests on it being one that lowers the interrupt mask. */
            {
                static int park_dump = 0;
                if (!park_dump && BE32((uint32_t)m68k->PC) == 0x00f81550u) {
                    park_dump = 1;
                    kprintf("[JIT:PARK] guest at %08x after %u interrupts: %08x %08x\n",
                            0x00f81550u, g_int_count,
                            guest_read_32(0x00f81550u), guest_read_32(0x00f81554u));
                }
            }
            /* Probe: where the guest actually is. When the Kickstart stalls, its PC says which
               routine it is sitting in - a STOP waiting for an interrupt, a timeout loop, or the
               ROM checksum pass. Cheaper than guessing, and it is read from core0. */
            {
                static uint32_t pc_tick = 0;
                if (((++pc_tick) & 0xFFFFu) == 0u)
                    wr32le(0xFFFFE034u, BE32(m68k->PC));
            }
            {
                static int ipl7_held;
                if (level < 7) ipl7_held = 0;
                else if (ipl7_held) level = 0;
                else ipl7_held = 1;
            }
            /* The Amiga's reset line again: a reset is how the Z3660's front panel and core0's
               config reload restart the machine, so re-read the ROM vector and start over. */
            /* The reset test asks for the flag, not for a fresh read: chipset_pending_ipl() above has
               just sampled the pins, so g_chipset_in_reset is current, and chipset_alive()'s second
               read_ipl() was HALF of the poll's AXI traffic - at the measured poll rate that is
               ~5 million GPIO reads per second for a boolean. `(level <= 0 && !alive) || in_reset`
               reduces to `in_reset`, which is what this asks. */
            if (chipset_seam_in_reset()) {
                bootprog(0xB0070003);
                kprintf("[JIT] external Amiga reset observed - waiting for release...\n");
                {
                    uint32_t rel_guard = 200000u;
                    while (!chipset_alive() && --rel_guard)
                        for (volatile int i = 0; i < 10000; i++) ;
                    if (!rel_guard)
                        kprintf("[JIT] reset-release wait timed out; proceeding anyway\n");
                }

                arm_dcache_invalidate(EXTROM_PHYS, 0x00100000u);   /* both ROM halves, 1 MB */

                {
                    static uint32_t reboot_count = 0;
                    uint32_t rom_hash = rom_hash16();   /* fresh read post-invalidate */
                    int feats_changed = feat_desc_apply(0);
                    if (rom_hash != g_last_rom_hash || feats_changed) {
                        kprintf("[JIT] re-boot #%u: flushing JIT (hash %08x, prev %08x%s)\n",
                                reboot_count, rom_hash, g_last_rom_hash,
                                feats_changed ? ", features changed" : "");
                        M68K_FlushCache();
                        g_last_rom_hash = rom_hash;
                    }
                    reboot_count++;
                }
                jit_levers_reset(m68k);
                z3660_boards_reset();
                arm_dcache_invalidate(ROM_RESET_VECTOR, 64u);
                asm volatile("dsb; isb" ::: "memory");

                g_rom_ssp = BE32(*(volatile uint32_t *)(uintptr_t)ROM_RESET_VECTOR);
                uint32_t rpc = BE32(*(volatile uint32_t *)(uintptr_t)(ROM_RESET_VECTOR + 4));
                if (rpc < 0x00F80000u || rpc > 0x00FFFFFFu) {
                    kprintf("[JIT] reset: ROM vector %08x implausible - forcing $F80000\n", rpc);
                    rpc = 0x00F80000u;
                }
                m68k->SR  = BE16((uint16_t)0x2700);
                m68k->VBR = 0;
                m68k->A[7].u32 = BE32(g_rom_ssp ? g_rom_ssp : (uint32_t)M68K_BOOT_SSP_DEFAULT);
                m68k->PC  = BE32(rpc);
                last_PC = 0xffffffff;
                bootprog(0xB0070004);
                kprintf("[JIT] Amiga released - m68k RE-BOOT from vector PC=%08x\n", rpc);
                continue;
            }
            if (level > 0) {
                int mask = (BE16(m68k->SR) >> 8) & 7;
                if (level == 7 || level > mask) {
                    take_m68k_interrupt(m68k, level);
                    chipset_ack_ipl(level);
                    last_PC = 0xffffffff;
                }
            }
        }
    } while(m68k->PC != 0);

    bootprog(0xB00E0000u);

    /* WHY THIS DUMP LIVES HERE AND NOT IN THE LOOP: the loop is `do { ... } while (m68k->PC != 0);`,
       so a PC==0 does not run another iteration - it LEAVES. The PC==0 branch inside the loop (added
       earlier, with the [JIT:RESET] line) could therefore never fire: every "PC=0 and SR=....."
       dump this port has printed came straight from here, with nothing saying what ran before it.
       The previous dispatch PC is that missing piece: it is the last 68k code that executed before
       the jump to zero. */
#if defined(Z3660_GATE_TRACE)
    /* The gate breadcrumb is printed on every way out of the loop, not only on `stuck`: a reset exit
       used to hide it entirely, which made "the gate never ran" and "the gate ran and the guest
       still died" look identical. Word 12 is the call counter so both cases are distinguishable. */
    {
        volatile uint32_t *g = (volatile uint32_t *)(uintptr_t)Z3660_DIAG_RESERVE_VA;
        uint32_t st = g[8];
        kprintf("[JIT:GATE] exit: calls=%u stage=%u addr=%08x sp=%08x value=%08x\n",
                (unsigned)g[12], (unsigned)st, (unsigned)g[9], (unsigned)g[10], (unsigned)g[11]);
        {
            uint32_t n = g[12], i, first = (n > 8u) ? (n - 8u) : 0u;
            for (i = first; i < n; i++) {
                uint32_t slot = (i & 7u) * 2u;
                kprintf("[JIT:GATE] #%u off=%08x val=%08x\n", (unsigned)i,
                        (unsigned)g[20 + slot], (unsigned)g[21 + slot]);
            }
        }
    }
#endif
    {
        uint16_t sr_now = BE16(m68k->SR);
        uint32_t a7 = BE32(m68k->A[7].u32);
        kprintf("[JIT:EXIT] PC=%08x (last dispatched %08x) SR=%04x A7=%08x USP=%08x ISP=%08x\n",
                (unsigned)BE32(m68k->PC), (unsigned)g_dispatch_prev, (unsigned)sr_now,
                (unsigned)a7, (unsigned)BE32(m68k->USP.u32), (unsigned)BE32(m68k->ISP.u32));
        kprintf("[JIT:EXIT] mode=%s, A7 %s USP\n",
                (sr_now & SR_S) ? ((sr_now & SR_M) ? "master" : "supervisor") : "user",
                (a7 == BE32(m68k->USP.u32)) ? "==" : "!=");
        if ((uint32_t)BE32(m68k->PC) == 0) {
            uint32_t prev = g_dispatch_prev;
            const char *where = "(no code)";
            if (prev >= 0x00E00000u && prev < 0x01000000u)      where = "ROM";
            else if (prev < 0x00200000u)                       where = "chip RAM";
            else if (prev >= 0x08000000u && prev < 0x10000000u) where = "Fast RAM";
            else if (prev >= 0x40000000u && prev < 0x50000000u) where = "Z3 RAM";
            kprintf("[JIT:EXIT] the guest jumped to 0 from %08x (%s) - that is the reset path\n",
                    (unsigned)prev, where);
            /* Who owns the jump: a `rts`/`rte` that popped 0 out of a stack, or the code itself
               branching to 0. The last instruction at `prev` says which - and the words on top of
               the CURRENT stack are the frame that was popped. */
            if (prev >= 0x08000000u && prev < 0x10000000u) {
                uint16_t insn = guest_read_16(prev & ~1u);
                const char *what = (insn == 0x4E75u) ? "rts popped a 0"
                                 : (insn == 0x4E73u) ? "rte popped a 0"
                                 : "code branched to 0";
                kprintf("[JIT:EXIT] cause: %s (insn %04x at %08x)\n", what,
                        (unsigned)insn, (unsigned)(prev & ~1u));
                uint32_t usp = BE32(m68k->USP.u32);
                if (usp >= 0x08000000u && usp < 0x10000000u)
                    kprintf("[JIT:EXIT] USP %08x: %08x %08x %08x %08x | -8: %08x %08x\n",
                            (unsigned)usp,
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)usp),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(usp + 4)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(usp + 8)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(usp + 12)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(usp - 8)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(usp - 4)));
            }
            /* The instructions around the last dispatch: the jump to 0 and the bogus pointer that
               caused it (A0=0x20000000 in the context) come from here, and reading them back says
               which instruction built the value. Fast RAM reads with no handshake. */
            if (prev >= 0x08000000u && prev < 0x10000000u) {
                uint32_t p = prev & ~1u;
                kprintf("[JIT:EXIT] code at %08x-8: %04x %04x %04x %04x | +0: %04x %04x %04x %04x"
                        " | +8: %04x %04x %04x %04x\n",
                        (unsigned)p,
                        guest_read_16(p - 8), guest_read_16(p - 6), guest_read_16(p - 4), guest_read_16(p - 2),
                        guest_read_16(p + 0), guest_read_16(p + 2), guest_read_16(p + 4), guest_read_16(p + 6),
                        guest_read_16(p + 8), guest_read_16(p + 10), guest_read_16(p + 12), guest_read_16(p + 14));
            }
        }
    }
    printf("[JIT] Back from translated code\n");
    print_context(m68k);
    M68K_DumpStats();

    /* Where the register traffic actually goes. Printed here, after the generated code has returned,
       because printing from inside the bank or the handlers is not safe. The nibble census says which
       256 MB region was touched - useless for Warp3D, which lives entirely in one region - so this
       prints the offset buckets: 0x100-byte steps of the register window, which turns a hot register
       into one visible number instead of hiding it in a region total. */
    {
        extern volatile uint32_t g_z3660_off_hits[32];
        extern volatile uint32_t g_z3660_off_base;
        extern volatile uint32_t g_z3660_census[16];
        uint32_t total = 0, i;
        for (i = 0; i < 32u; i++) total += g_z3660_off_hits[i];
        kprintf("[Z3660:OFF] window base %08x, %u hits in the first 8 KB\n",
                (unsigned)g_z3660_off_base, (unsigned)total);
        for (i = 0; i < 32u; i++)
            if (g_z3660_off_hits[i])
                kprintf("[Z3660:OFF]   +%04x..+%04x : %u\n",
                        (unsigned)(i * 0x100u), (unsigned)(i * 0x100u + 0xFFu),
                        (unsigned)g_z3660_off_hits[i]);
        kprintf("[Z3660:CENSUS] by nibble:");
        for (i = 0; i < 16u; i++)
            if (g_z3660_census[i]) kprintf(" %u:%u", (unsigned)i, (unsigned)g_z3660_census[i]);
        kprintf("\n");
    }
}
