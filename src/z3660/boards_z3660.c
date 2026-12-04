/*
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660: the software side of the machine - the Zorro autoconfig of the board's own cards, the
   routing of their registers to core0, the DDR windows they use and the overlay (OVL).

   On this board the FPGA drives the autoconfig only while a REAL CPU is in charge (that is the 060
   / motherboard-CPU path of Z3660/src/main.c: ENABLE_RTG_AUTOCONFIG, ENABLE_256MB_AUTOCONFIG...).
   When an emulator runs, core0 turns all of that OFF and the CPU side answers the autoconfig
   itself: that is what z3660_dev/Z3660_emu/src/cpu_emulator.cpp does (read_autoconfig_z2/z3 with
   the nibble tables, write_autoconfig_z2/z3 capturing the base the guest assigns) and what this
   file ports.

   The three windows, exactly as the emulator lays them out:
     - Z3 RAM      (256 MB, product 2, base picked by the guest) -> DDR 0x20000000, cached;
     - RTG         (128 MB, product 1) -> frame buffer from window+0x200000, mapped to RTG_BASE+;
       the first 2 MB of the window are the *registers* and are NOT memory: every access there is
       served by core0 through the SHARED handshake (write/read_rtg_register);
     - SCSI/floppy (64 kB, Zorro II, product 3) -> same register layout: < 0x2000 RTG registers,
       0x2000-0x6000 SCSI/floppy registers, >= 0x80000 the boot ROM area out of DDR.
   Because those register pages are emulated and not memory, their sections stay trapped in the
   section map: a guest access faults into the data abort handler and lands in the router below
   (z3660_board_read/write_32), which either answers it here or lets it fall through to the bus.

   STATE: autoconfig, base capture, window mapping, register routing and OVL are ported. Not
   ported (or deliberately simplified, all marked with TODO inside):
     - the direct read of the video formatter at RTG offset 0x17C (the emulator bypasses core0
       there; here it goes to core0 like any other register until proven otherwise);
     - the per-size register paths: 8/16-bit accesses to a register window read the 32-bit register
       and pick the lane with (address & 3), the same convention ps_read_8/16 use for the bus;
     - the SCSI boot ROM / floppy ROM areas: the emulator reads the >= 0x80000 area from
       RTG_BASE+offset, and that is what we do too. */

#include <stdint.h>

#include "support.h"
#include "z3660_memmap.h"
#include "z3660_shared.h"
#include "z3660_bank_table.h"

/* The "shut up" fall-through of the autoconfig chains: when a board has been walked past, the
   cycle goes to the bus (cpu_emulator.cpp calls ps_read_32 in the same spot). */
extern unsigned int ps_read_32(unsigned int address);

/* M68k_LINEF.c: clean + invalidate the whole L1 data cache by set/way, and the runtime switch
   that governs it (jit_levers.c). Both are used here so core0 sees guest buffers this core
   wrote through its write-back lines - and sees them gone before it writes a DMA target. */
extern void clear_entire_dcache(void);
extern volatile uint32_t g_guest_dcache_clean;
extern volatile uint32_t g_flush_gen_mode;

/* ---------------------------------------------------------------------------------------------
   Publish this core's guest data to DDR: L1 *and* L2.

   The L1 alone is not enough on this board, and that is the whole mistake this file made until
   now. The PL310 is the L2, and core0 flushes it around every access of its own that touches
   guest memory (Xil_L2CacheFlush in scsi/scsi.c:284, rtg/rtg.c:999, cpu_emulator.c:181/292) -
   which means its reads are answered from DDR, not from the cache hierarchy. A line dirty in
   core1's L1 never reaches L2, and a line dirty in L2 never reaches DDR, so both have to be
   cleaned before core0 is allowed to read the buffer. Cleaning L1 only is why the JIT at full
   speed handed core0 old sectors while a slow JIT (which thrashed both levels by accident)
   worked. Sequence copied from Xilinx's Xil_L2CacheFlush(): clean+invalidate by way, then the
   cache sync, then restore the debug control register. */
void z3660_guest_cache_flush(void)
{
    /* L1 only. The L2 (PL310) experiment was a dead end: flushing the shared L2 on
       every cache-clear and every IPL edge, with its write-back disabled globally
       while it runs, starved core0 so badly that arming the fast flush hung the
       machine outright - and its registers are not even readable over JTAG to
       diagnose it. The evidence that mattered came from the console instead: the
       guest branched to 0 from a JMP whose memory already said 00F8147A, i.e. stale
       *translated code*, which is why the fix belongs in the dispatcher (mt_Gen) and
       not in the caches. */
    clear_entire_dcache();
    asm volatile("dsb" ::: "memory");
}

/* ---- State (mirrors cpu_emulator.cpp) ---- */
static uint32_t g_z2_enabled, g_z3_enabled;        /* what core0 says this machine has        */
static uint32_t z3660_z3_mask(uint32_t raw);       /* Z3660_Z3_BOARDS, applied on every read  */
/* Canaries bracketing the autoconfig state. That state has been caught holding addresses
   (0xff000110, 0xff8057fc) instead of the small bitmaps they are, so something writes here that
   must not: a guest cycle landing in the wrong place, most likely. The timer's heartbeat prints
   them, so the moment it happens is visible rather than only the wreck afterwards. */
uint32_t g_autoc_canary_lo = 0xC0FFEE01u;
static uint32_t g_configured_z2, g_configured_z3;  /* boards the guest has configured already */
static uint32_t g_shutup_z2, g_shutup_z3;          /* the guest has walked past them          */
uint32_t g_autoc_canary_hi = 0xC0FFEE02u;
static uint32_t g_base_scsi, g_base_rtg, g_base_z3ram;

/* Published for SYSDataAbortHandler (vectors.c) the moment the board is placed at autoconfig: the
   abort handler answers the register megabyte straight from there instead of walking the whole
   generic dispatch. Defined at the bottom of this file, next to the services it calls. */
extern volatile uint32_t g_z3660_rtg_page;
static int      g_ovl = 1;                         /* Gary's overlay: ROM over $0-$7FFFF      */

#define MANUF_ID 0x144B   /* "Double H Tech", as the emulator and the Amiga drivers expect */

/* Bisection instruments: the loop's ALIVE line, the bus/window traces and the A9 heartbeat hang
   off this. They did their job - they are what found the board ROM announcement - and a running
   system does not want them: the ALIVE line alone floods at one per 1024 passes. Set to 1 when
   something has to be chased again. */
#define Z3660_ARM_TRACES 0
#define AUTOC_NIBBLE(CODE, NIBBLE) ((~(uint32_t)(CODE) << (28 - (NIBBLE) * 4)) | 0x0FFFFFFFu)

/* Whether core0 has loaded the SCSI boot ROM into the emulator's view (the reference:
   shared->scsiboot_rom_loaded, cpu_emulator.cpp). It decides the *type* nibble of the second Z3
   board and whether that board advertises er_InitDiagVec. Read fresh, like the emulator does. */
static int scsiboot_loaded(void) { return sh_read(SH_scsiboot_rom_loaded) != 0; }

/* Windows of the configured boards (cpu_emulator.cpp) */
#define WIN_SCSI_SIZE     0x00200000u   /* the Z2 board's window: 1 MB section, 64 kB used   */
#define WIN_RTG_SIZE      0x08000000u   /* the Z3 board's: 128 MB                            */
#define WIN_Z3RAM_SIZE    (Z3RAM_SIZE_MB << 20)
#define WIN_REG_PAGES     0x006000u     /* < 0x2000 RTG regs, 0x2000-0x6000 SCSI/floppy      */
#define WIN_BOOTROM_OFF   0x00080000u   /* from here on the boot ROM area, out of DDR        */

/* DDR backing of the windows (cpu_emulator.cpp: Z3660_RTG_BASE / Z3660_Z3RAM_BASE). The RTG
   window's memory half and the SCSI board's boot-ROM area both come out of the RTG DDR block. */
#define WIN_RTG_DDR       RTG_DDR_BASE
/* core0 (Z3660/src/scsi/scsi.c) loads z3660_scsi.rom and copies it to 0x10006000 - the RTG DDR
   base the FIRMWARE uses - and that is what the board's 0x9F vector points at (+0x6000). The port
   reads its window from RTG_DDR_BASE (0x18000000), so serving the ROM from there handed the guest
   something that was not a boot ROM: no 0x4AFC signature, no driver, no units. */
/* Asked for out loud: what does the guest actually do with the SCSI/floppy registers? Bounded
   per direction, prints the offset and the value so a driver that reads a register and gives up
   is visible as the read it made, not as silence. Turn to 0 when the question is answered. */
#define Z3660_TRACE_SCSI  0
static uint32_t g_scsi_trace_rd, g_scsi_trace_wr;

#define SCSI_ROM_DDR      0x10000000u
#define SCSI_ROM_OFF      0x00006000u
#define SCSI_ROM_LEN      0x00020000u

/* ---- Talking to core0: the register windows are services, not memory ----
   (Z3660/src/cpu_emulator.c emulator_thread serves them in the emulator boot modes;
   Z3660_emu/src/main.cpp is the twin. Both sides are little-endian words in the OCM, hence
   sh_read/sh_write.) */

/* Wait for core0 to pick a request up. It has to be bounded: the only thing that clears these words
   is core0's service loop, so if it does not answer - it is not running in this boot mode, or it is
   stuck inside the register handler itself - an unguarded spin freezes the whole machine (the guest
   never gets its bus cycle back) leaving no clue at all. Bounded, it says so once and hands the
   guest a dead register instead. */
/* ---- Cost of the OCM mailbox, measured ------------------------------------------------
   The RTG/SCSI windows are NOT served through arm_read_amiga/ps_read_*: they go through the OCM
   mailbox (sh_write addr, flag, sh_served poll, sh_read data). So the question "why is this slower
   than Z3660_emu or than the ZZ9000 on MiSTer" is a question about THIS path, and it needs numbers:
   how many accesses, and how many ARM cycles each one costs (PMCCNTR is enabled by
   init_pmu_cycle_counter in armhf/vectors.c). Reported every Z3660_SHM_REPORT accesses. */
static uint32_t g_shm_n, g_shm_cycles, g_shm_max, g_shm_poll_max;
/* Reads and writes apart: a poll of a status register is a READ, an operation submitted to the
   3D core is a WRITE. Only the split says whether the guest is paying more per operation or
   making many more of them. */
static uint32_t g_shm_rd, g_shm_wr;
/* RTG alone, and who took the worst hit: the global mean is dominated by disk reads (tens of ms),
   so the only way to see the register path is to keep its own totals. */
static uint32_t g_shm_rtg_cyc, g_shm_worst_addr;
/* Last card registers the guest read: offset in the high half, the value returned in the low half.
   When the guest is spinning in a wait loop the question is not how fast the mailbox is but WHAT it
   waits for, and whether the answer ever changes. Two stores per read. */
volatile uint32_t g_rtg_rd_ring[16];
volatile uint32_t g_rtg_rd_n;
static const char *g_shm_worst_what;
static void g_shm_cyc_rtg_add(uint32_t c) { g_shm_rtg_cyc += c; }
#define Z3660_SHM_REPORT 8192u

static inline uint32_t arm_cycles(void)
{
#if !defined(__aarch64__)
    uint32_t c;
    asm volatile("isb\n\tmrc p15, 0, %0, c9, c13, 0" : "=r"(c) :: "memory");
    return c;
#else
    return 0;
#endif
}

/* A single access that straddles PMCCNTR's 4 s wrap reads as ~4.29 G cycles and poisons every sum
   it lands in - the first version of this report printed a mean larger than the window it claimed,
   which is arithmetic proof of the wrap. Nothing legitimate takes 187 ms inside one mailbox round
   trip, so that is the cap, and the window itself is timed in VBLANKs, which do not wrap. */
static inline uint32_t cyc_delta(uint32_t t0)
{
    uint32_t d = arm_cycles() - t0;
    return (d > 200000000u) ? 200000000u : d;
}

static void shm_report(void)
{
    static uint32_t t_prev;
    if (g_shm_n < Z3660_SHM_REPORT)
        return;
    /* One line per ~0.9 s of ARM time at most. The point is to answer two different questions at
       once: how much a mailbox round trip costs (mean cycles per access) and how many the guest
       asks for per second (n over the window). A guest that is ten times faster can be ten times
       slower end to end either by paying ten times more per access or by making ten times more of
       them - and only the pair tells them apart. PMCCNTR wraps every 4 s, so the window has to
       stay well below that. */
    {
        extern volatile uint32_t g_int_lvl[8];
        uint32_t span = g_int_lvl[3] - t_prev;      /* VBLANKs: a clock that cannot wrap on us */
        extern volatile uint32_t g_z3660_ran_reg_get, g_z3660_ran_reg_put;
        extern volatile uint32_t g_z3660_ran_seam_get, g_z3660_ran_seam_put;
        extern volatile uint32_t g_z3660_ran_ram_get, g_z3660_ran_ram_put;
        extern volatile uint32_t g_z3660_bank_emitted, g_z3660_bank_fallback;
        static uint32_t told;
        if (t_prev != 0u && span < 50u)             /* ~1 s of guest time: keep accumulating */
            return;
        t_prev = g_int_lvl[3];
        if (told < 240u) {
            told++;
            kprintf("[Z3660:SHM] %u acc r%u/w%u in %u vb | all mean %u, rtg mean %u | "
                    "worst %u cyc @ %s %04x, poll worst %u | reg %u/%u seam %u/%u ram %u/%u em %u fb %u\n",
                    (unsigned)g_shm_n, (unsigned)g_shm_rd, (unsigned)g_shm_wr, (unsigned)span,
                    (unsigned)(g_shm_n ? g_shm_cycles / g_shm_n : 0u),
                    (unsigned)((g_shm_rd + g_shm_wr) ? g_shm_rtg_cyc / (g_shm_rd + g_shm_wr) : 0u),
                    (unsigned)g_shm_max,
                    g_shm_worst_what ? g_shm_worst_what : "?", (unsigned)(g_shm_worst_addr & 0xFFFFu),
                    (unsigned)g_shm_poll_max,
                    (unsigned)g_z3660_ran_reg_get, (unsigned)g_z3660_ran_reg_put,
                    (unsigned)g_z3660_ran_seam_get, (unsigned)g_z3660_ran_seam_put,
                    (unsigned)g_z3660_ran_ram_get, (unsigned)g_z3660_ran_ram_put,
                    (unsigned)g_z3660_bank_emitted, (unsigned)g_z3660_bank_fallback);
        }
        g_shm_n = g_shm_rd = g_shm_wr = g_shm_cycles = g_shm_rtg_cyc = g_shm_max = g_shm_poll_max = 0;
    }
}

static uint32_t sh_served(unsigned off, const char *what, uint32_t addr)
{
    /* The bound has to cover the slowest legitimate handler, not just a bus cycle. core0's
       PIFLP_CMD_DRIVER prints eight long lines while it builds the ADF nodes - about 700 characters
       at 115200 baud, so ~65 ms - and 2000000 spins (~30 ms) expired in the middle of it: the port
       reported "core0 never answered", returned early and left the service flag set, so the guest's
       command was abandoned and the next one landed on a stale handshake. 100000000 spins is about
       1.5 s, twenty times the worst case seen, and still bounded. */
    /* NO GIVING UP. Z3660_emu waits with `while(shared->write_rtg==1){NOP;}` - unbounded - and that
       is the behaviour a card handshake needs: abandoning a request leaves the service flag set and
       the NEXT request lands on a stale handshake, which is how a driver ends up polling a status
       that never changes. The old 1.5 s bound was there so a dead core0 would not hang silently, so
       it is kept as a WARNING instead of an exit: shout once per second and keep waiting. */
    uint32_t t0 = arm_cycles(), polls = 0, said = 0;
    for (;;) {
        polls++;
        if (sh_read(off) == 0u) {
            uint32_t used = cyc_delta(t0);
            if (used > g_shm_max) { g_shm_max = used; g_shm_worst_addr = addr; g_shm_worst_what = what; }
            if (polls > g_shm_poll_max) g_shm_poll_max = polls;
            return 1u;
        }
        if ((polls & 0xFFFFFu) == 0u && said < 8u) {
            said++;
            kprintf("[Z3660:SH] still waiting for core0 on %s(%04x) after %u spins\n",
                    what, (unsigned)addr, (unsigned)polls);
        }
    }
}

/* Clean+invalidate the whole L1 data cache. Z3660_emu calls Xil_L1DCacheFlush() before it hands a
   buffer to a service (uae_emulator.cpp:63/78, main.cpp:319/327/376), and the card's handlers read
   their command structures out of guest memory: without this, core0 reads whatever this core still
   holds dirty. Used only on the 3D/blitter op registers, never per pixel. */
static inline void l1_dcache_flush_all(void)
{
#if !defined(__aarch64__)
    asm volatile("dsb\n\tmcr p15, 0, %0, c7, c14, 0\n\tdsb\n\tisb" :: "r"(0) : "memory");
#endif
}

/* RTG register trace: how the Amiga driver tells core0 the mode, the pan and the visible buffer. */
#define Z3660_RTG_TRACE_MAX 0u
static uint32_t g_rtg_trace_n;
static uint32_t g_pan_dumps;

/* forward declarations for the timed wrappers below */
static uint32_t sh_read_rtg_inner(uint16_t addr);
static void sh_write_rtg_inner(uint16_t addr, uint32_t data);
static uint32_t sh_read_scsi_inner(uint16_t addr);
static void sh_write_scsi_inner(uint16_t addr, uint32_t data);
static uint32_t sh_read_floppy_inner(uint16_t addr);
static void sh_write_floppy_inner(uint16_t addr, uint32_t data);

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static uint32_t sh_read_rtg(uint16_t addr)
{
    /* The VBLANK status register, answered here exactly as Z3660_emu does
       (uae_emulator.cpp:471-477: `if (add == REG_ZZ_VBLANK_STATUS) return *(u32*)FMT`).
       A double-buffered demo polls this every frame to sync; through the mailbox each poll
       measured ~143 us, so the poll - not the drawing - was pacing the demo. This port had it
       listed as "not ported ... goes to core0 until proven otherwise"; it is proven. */
    if ((addr & ~3u) == 0x17Cu)
        return rd32le(Z3660_VIDEO_FMT_PTR);

    uint32_t t0 = arm_cycles();
    uint32_t r = sh_read_rtg_inner(addr);
    uint32_t used = cyc_delta(t0);
    g_rtg_rd_ring[(g_rtg_rd_n++) & 15u] = ((uint32_t)addr << 16) | (r & 0xFFFFu);
    g_shm_n++; g_shm_rd++; g_shm_cyc_rtg_add(used); g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
    return r;
}

static uint32_t sh_read_rtg_inner(uint16_t addr)
{
    /* Same trace as the write side: what the driver READS back from the RTG registers is what it
       uses to compute its own pitch and origin, so a wrong readback shows up as a wrong geometry. */
    if ((addr < 0x6000u) && (g_rtg_trace_n < Z3660_RTG_TRACE_MAX)) {
        g_rtg_trace_n++;
        kprintf("[Z3660:RTG] rd %04x\n", (unsigned)addr);
    }
    sh_write(SH_read_rtg_addr, addr);
    sh_write(SH_read_rtg, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_read_rtg, "read_rtg", addr))
        return 0xFFFFFFFFu;                     /* a dead register, not a frozen core */
    return sh_read(SH_read_rtg_data);
}

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static void sh_write_rtg(uint16_t addr, uint32_t data)
{
    uint32_t t0 = arm_cycles();
    sh_write_rtg_inner(addr, data);
    uint32_t used = cyc_delta(t0);
    g_shm_n++; g_shm_wr++; g_shm_cyc_rtg_add(used); g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
}

static void sh_write_rtg_inner(uint16_t addr, uint32_t data)
{
    /* Trace of the RTG control registers: this is how the Amiga driver tells core0 the mode, the pan
       and the visible buffer, so it is the only place that can explain a frame that comes out with
       the wrong geometry. Bounded, and only the register area (below the boot ROM window at 0x6000):
       the frame buffer writes never come through here. */
    if ((addr < 0x6000u) && (g_rtg_trace_n < Z3660_RTG_TRACE_MAX)) {
        g_rtg_trace_n++;
        kprintf("[Z3660:RTG] wr %04x = %08x\n", (unsigned)addr, (unsigned)data);
        if (g_rtg_trace_n == Z3660_RTG_TRACE_MAX)
            kprintf("[Z3660:RTG] (trace budget spent)\n");
    }
    /* Stack guard, asked at the one place the guest changes the video mode. The park that kills
       the core always lands right after `video mode: 640x480 8 bit color` with SP=FFFFFF20 and
       overrun 6801184 - a stack pointer that is not a stack - so the question is whether it was
       already broken BEFORE the mode change or inside it. This reads the real SP and the guard
       word painted at the bottom of arm_stack (start of the boot) and prints only when something
       looks wrong, so a normal boot adds nothing to the log. */
    {
        extern uint32_t *z3660_stack_guard(void);          /* start_z3660.c */
        uint32_t *g = z3660_stack_guard();
        uint32_t sp_now;
        asm volatile("mov %0, sp" : "=r"(sp_now));
        if (g && (sp_now < (uint32_t)(uintptr_t)(g + 1) || *g != 0x5A5AA5A5u)) {
            kprintf("[Z3660:STACK] before rtg write %04x: sp=%08x guard=%08x low=%08x - %s\n",
                    (unsigned)addr, (unsigned)sp_now, (unsigned)(g ? *g : 0u),
                    (unsigned)(uintptr_t)g,
                    (sp_now < (uint32_t)(uintptr_t)(g + 1)) ? "SP BELOW STACK" : "GUARD SMASHED");
        }
    }
    sh_write(SH_write_rtg_addr, addr);
    sh_write(SH_write_rtg_data, data);
    sh_write(SH_write_rtg, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_write_rtg, "write_rtg", addr))
        return;
}

/* The last SCSI register the guest touched, kept only for the bus-error report. When the guest
   goes off into unmapped Z3 space right after a disk operation, this is the only breadcrumb that
   says WHICH unit and WHICH command were in flight. */
volatile uint32_t g_z3660_last_scsi_reg = 0xFFFFFFFFu;
volatile uint32_t g_z3660_last_scsi_val = 0xFFFFFFFFu;

/* Clean+invalidate BEFORE core0 touches a buffer - exactly what Z3660_emu does with
   Xil_L1DCacheFlush() at main.cpp:336/344/349, just narrowed to the range in flight.

   Cleaning first is what makes it safe in both directions at once: this core's dirty lines reach
   DDR before core0 reads the buffer out (a disk write), and they are gone before core0 writes it
   (a disk read, or one of the boot-time copies). */

/* The length/destination of the transfer in flight, taken from the registers the driver writes
   just before the command (0x24 = WORD2, 0x28 = WORD3). */
static uint32_t g_scsi_dma_len, g_scsi_dma_addr;

/* Only the guest's RAM takes part in a transfer: Fast RAM and the Z3 board, both mapped write-back
   on this core. Anything else (chip RAM, which goes over the bus, or a trapped window) needs no
   maintenance and must not be touched by address here. */
static int z3660_dma_mapped(uint32_t a)
{
    return (a >= 0x08000000u && a < 0x10000000u) || (a >= 0x40000000u && a < 0x50000000u);
}

static void z3660_dma_flush(uint32_t addr, uint32_t len)
{
    if (!z3660_dma_mapped(addr) || len == 0u || len > 0x00400000u)
        return;
    /* arm_flush_cache() aligns the START down to a cache line but walks `while (addr < top)` from
       there, so the trailing partial line is never touched: a 512-byte block read into an address
       that is not 32-byte aligned left up to 31 stale bytes at the END of every buffer. That is
       enough to corrupt the tail of a filesystem block - the system boots (root block, first bytes
       of each structure) and then faults following a garbage pointer while scanning directories.
       So round the end up here as well. */
    {
        uint32_t lo = addr & ~31u;
        uint32_t hi = (addr + len + 31u) & ~31u;
        arm_flush_cache((intptr_t)lo, hi - lo);    /* clean + invalidate, like the emulator */
    }
}

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static uint32_t sh_read_scsi(uint16_t addr)
{
    uint32_t t0 = arm_cycles();
    uint32_t r = sh_read_scsi_inner(addr);
    uint32_t used = cyc_delta(t0);
    g_shm_n++; g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
    return r;
}

static uint32_t sh_read_scsi_inner(uint16_t addr)      /* the emulator's read_scsi_register(addr, 2) */
{
    /* ---- DMA coherency with core0, taken from the emulator ------------------------------
       Z3660_emu does this in read_scsi_register (main.cpp:243-352), because these are the
       register accesses that make core0 touch guest memory: it flushes the WHOLE L1 data
       cache before the handshake. Doing it per command there instead of per range is what
       makes it robust - the narrow [0x24,0x28) range the write path used here misses the
       buffers whenever those two registers are not the ones in flight, and with the JIT
       running at full speed that is every boot: the guest reads sectors faster than the
       stale lines drain, core0 hands back the previous contents and the system dies in
       Kickstart. Cleaning (not invalidating) before the handshake is right for both
       directions: dirty lines reach DDR before core0 reads them, and they are gone before
       core0 writes the buffer, so the read that follows refetches from DDR. */
    if (g_guest_dcache_clean) {
        switch (addr) {
        case 0x84u: case 0x9Cu: case 0x10u: case 0x58u: case 0x14u: case 0x0Cu:
        case 0x5Cu: case 0x7Cu: case 0x18u: case 0x1Cu: case 0x70u: case 0x20u:
        case 0x60u: case 0x00u: case 0x8Cu:
        case 0x64u: case 0x04u: case 0x88u:
            z3660_guest_cache_flush();
            break;
        case 0x24u:
        default:
            break;
        }
    }

    sh_write(SH_read_scsi_addr, addr);
    sh_write(SH_read_scsi_type, 2u);
    sh_write(SH_read_scsi, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_read_scsi, "read_scsi", addr))
        return 0xFFFFFFFFu;
    uint32_t v = sh_read(SH_read_scsi_data);
    /* No cap: every access that reaches core0's SCSI service is printed. A cap here silenced
       exactly the window traffic this bring-up is chasing (the DiagArea at +0x6000 goes over
       this same service). */
    if (Z3660_TRACE_SCSI) {
        g_scsi_trace_rd++;
        kprintf("[Z3660:SCSI] rd %03x = %08x\n", addr, v);
    }
    return v;
}

/* Read a word straight out of the boot ROM as core0 holds it, for comparing a copy in guest RAM
   against the source. Used only by the bring-up dump in check_bus_error(). */
uint32_t z3660_rom_word(uint16_t off)
{
    return sh_read_scsi((uint16_t)(0x4000u + off));
}

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static void sh_write_scsi(uint16_t addr, uint32_t data)
{
    uint32_t t0 = arm_cycles();
    sh_write_scsi_inner(addr, data);
    uint32_t used = cyc_delta(t0);
    g_shm_n++; g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
}

static void sh_write_scsi_inner(uint16_t addr, uint32_t data)
{
    /* Same list as the read side, because Z3660_emu keeps it in BOTH handlers
       (write_scsi_register main.cpp:241-272 and read_scsi_register 243-352): the
       guest may set the buffer address and the command either way, and whichever
       register access carries it is the moment the data has to be in DDR. ADDR2
       (0x24) is skipped in the emulator and skipped here. */
    if (g_guest_dcache_clean) {
        switch (addr) {
        case 0x84u: case 0x9Cu: case 0x10u: case 0x58u: case 0x14u: case 0x0Cu:
        case 0x5Cu: case 0x7Cu: case 0x18u: case 0x1Cu: case 0x70u: case 0x20u:
        case 0x60u: case 0x00u: case 0x8Cu:
        case 0x64u: case 0x04u: case 0x88u:
            z3660_guest_cache_flush();
            break;
        case 0x24u:
        default:
            break;
        }
    }
    g_z3660_last_scsi_reg = addr;
    g_z3660_last_scsi_val = data;
    /* ---- DMA coherency with core0 -------------------------------------------------------
       core0 moves the data of every transfer through this same register file, straight into
       (or out of) the guest's RAM. Those buffers are mapped write-back on this core, so:

         - a READ that core0 lands in guest RAM leaves this core's L1 holding whatever was
           there BEFORE the transfer (stale), and
         - a WRITE whose data core0 reads from guest RAM sees DDR, missing this core's dirty
           lines.

       Neither is fatal, both are silent, and they depend on which lines happened to be cached -
       which is exactly the intermittency measured: the same boot worked when the floppy driver
       was copied to one address and faulted on another, and the whole driver sat at the wrong
       place because its copy had been fetched before core0 rewrote it.

       So every command that makes core0 touch guest memory is bracketed here, and the maintenance
       is a clean+invalidate BEFORE the handshake - the same call Z3660_emu makes
       (Xil_L1DCacheFlush() at main.cpp:336/344/349), only narrowed to the range in flight.
       Doing it before, and cleaning, is what makes it safe for both directions: the guest's dirty
       data reaches DDR before core0 reads the buffer, and the lines are gone before core0 writes
       it. An invalidate-only AFTER the transfer would throw away dirty lines instead of writing
       them back - and losing exec's free-list updates shows up exactly as overlapping AllocMem
       blocks. 0x24/0x28 are the length/destination the driver writes just before the command. */
    if (addr == 0x24u) g_scsi_dma_len = data;
    if (addr == 0x28u) g_scsi_dma_addr = data;

    switch (addr) {
    case 0x00u: case 0x60u: case 0x8cu:                 /* WRITE / WRITE64 / WRITEBYTES */
    case 0x04u: case 0x64u: case 0x88u:                 /* READ / READ64 / READBYTES */
        z3660_dma_flush(g_scsi_dma_addr, g_scsi_dma_len);
        break;
    case 0x50u:                                          /* DRIVER: 256 KB copy of the driver */
        z3660_dma_flush(data, 0x00040000u);
        break;
    case 0x78u:                                          /* COPYFS: a relocated filesystem */
        z3660_dma_flush(data, 0x00010000u);
        break;
    case 0x80u:                                          /* SETFSH: handler patched in the node */
        z3660_dma_flush(data, 0x00000040u);
        break;
    default:
        break;
    }

    sh_write(SH_write_scsi_addr, addr);
    sh_write(SH_write_scsi_data, data);
    sh_write(SH_write_scsi_type, 2u);
    sh_write(SH_write_scsi, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_write_scsi, "write_scsi", addr))
        return;
    if (Z3660_TRACE_SCSI) {
        g_scsi_trace_wr++;
        kprintf("[Z3660:SCSI] wr %03x = %08x\n", addr, data);
    }
}

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static uint32_t sh_read_floppy(uint16_t addr)
{
    uint32_t t0 = arm_cycles();
    uint32_t r = sh_read_floppy_inner(addr);
    uint32_t used = cyc_delta(t0);
    g_shm_n++; g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
    return r;
}

static uint32_t sh_read_floppy_inner(uint16_t addr)
{
    /* Same rule as the SCSI file, and the same case list Z3660_emu uses in
       read_floppy_register (main.cpp:427-455): these are the accesses that make
       core0 move ADF sectors through guest RAM, so the whole L1 data cache is
       cleaned before the handshake. ADDR2, SECPERTRACK, the per-drive BLOCKSIZEn
       and DISKINSERTED change nothing in memory and skip it, exactly like there. */
    if (g_guest_dcache_clean) {
        switch (addr) {
        case 0x464u: case 0x460u: case 0x474u: case 0x40Cu: case 0x478u: case 0x46Cu:
        case 0x4C0u: case 0x4C4u: case 0x4C8u: case 0x4CCu:
        case 0x4D0u: case 0x4D4u: case 0x4D8u: case 0x4DCu:
        case 0x434u: case 0x45Cu: case 0x404u: case 0x458u: case 0x400u:
            z3660_guest_cache_flush();
            break;
        default:
            break;
        }
    }

    sh_write(SH_read_floppy_addr, addr);
    sh_write(SH_read_floppy_type, 2u);
    sh_write(SH_read_floppy, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_read_floppy, "read_floppy", addr))
        return 0xFFFFFFFFu;
    return sh_read(SH_read_floppy_data);
}

static unsigned z3660_drv_dumps;

/* Timed wrapper: one OCM mailbox round trip, measured in ARM cycles (see shm_report). */
static void sh_write_floppy(uint16_t addr, uint32_t data)
{
    uint32_t t0 = arm_cycles();
    sh_write_floppy_inner(addr, data);
    uint32_t used = cyc_delta(t0);
    g_shm_n++; g_shm_cycles += used;
    if (used > g_shm_max) g_shm_max = used;
    shm_report();
}

static void sh_write_floppy_inner(uint16_t addr, uint32_t data)
{
    /* Z3660_emu's write_floppy_register (main.cpp:357-393): the buffer address is
       written through PIFLP_CMD_READ_ADDR1 (0x434), which is the access that has to
       find the guest's data in DDR - it was missing here, and it is the one that
       actually carries the buffer. TOTALSECTORS comes from the same list. */
    if (g_guest_dcache_clean) {
        switch (addr) {
        case 0x464u: case 0x460u: case 0x474u: case 0x40Cu: case 0x478u: case 0x46Cu:
        case 0x4C0u: case 0x4C4u: case 0x4C8u: case 0x4CCu:
        case 0x4D0u: case 0x4D4u: case 0x4D8u: case 0x4DCu:
        case 0x434u: case 0x45Cu: case 0x404u: case 0x458u: case 0x400u:
            z3660_guest_cache_flush();
            break;
        default:
            break;
        }
    }
    /* Same rule as the SCSI file, before the handshake: the floppy driver is copied into guest RAM
       by core0 and its ADF nodes are patched there. PIFLP_CMD_DRIVER (0x48C) and SETFSH (0x49C)
       carry the destination. */
    if (addr == 0x48Cu)
        z3660_dma_flush(data, 0x00040000u);
    if (addr == 0x49Cu)
        z3660_dma_flush(data, 0x00000040u);

    sh_write(SH_write_floppy_addr, addr);
    sh_write(SH_write_floppy_data, data);
    sh_write(SH_write_floppy_type, 2u);
    sh_write(SH_write_floppy, 1u);
    asm volatile("dsb" ::: "memory");
    sh_write(SH_shared_data, 1u);
    if (!sh_served(SH_write_floppy, "write_floppy", addr))
        return;
    /* One-shot dump of the floppy driver right after core0 builds it. Everything the guest needs
       to get from "the boot ROM called InitResident" to "the driver runs" is in here:
         base+0x28   the Resident (rt_Init = base+0x17B0)
         base+0x17B0 the RTF_AUTOINIT table {size, vectors, structure, init}
         base+0x2004 the device vectors (hunk 1), every entry relocated into hunk 0
         base+0x6F2  init_device itself (hunk 0 0x6CA + the 0x28 the data starts at)
       and finally exec's own code at $F810E0, the InitResident/MakeLibrary path the guest is in
       when it leaves for 2C790804. */
    if (addr == 0x48Cu && z3660_drv_dumps < 1) {
        z3660_drv_dumps++;
        uint32_t b = data;
        if (b >= 0x08000000u && b < 0x10000000u) {
            static const struct { uint32_t off; unsigned n; const char *tag; } d[] = {
                { 0x0028u,  8, "d1res" },
                { 0x17B0u,  5, "d2tbl" },
                { 0x2004u,  8, "d3vec" },
                { 0x06F2u, 16, "d4ini" },
            };
            arm_flush_cache((intptr_t)b, 0x00040000u);
            /* Four words per line, and short: core0's outbyte() gives up on the semaphore after
               2000000 spins and then writes anyway, so a long line from here gets shredded
               character by character inside core0's own output. Short lines survive. */
            for (unsigned k = 0; k < 4; k++) {
                for (unsigned j = 0; j < d[k].n; j += 4) {
                    kprintf("[Z3660] %s+%02x:", d[k].tag, (unsigned)(d[k].off + j * 4u));
                    for (unsigned i = j; i < j + 4 && i < d[k].n; i++)
                        kprintf(" %08x",
                                (unsigned)BE32(*(volatile uint32_t *)
                                               (uintptr_t)(b + d[k].off + i * 4u)));
                    kprintf("\n");
                }
            }
            for (unsigned j = 0; j < 16; j += 4) {
                kprintf("[Z3660] d5exe+%02x:", j * 4u);
                for (unsigned i = j; i < j + 4; i++)
                    kprintf(" %08x",
                            (unsigned)BE32(*(volatile uint32_t *)
                                           (uintptr_t)(0x00F810E0u + i * 4u)));
                kprintf("\n");
            }
        }
    }
}

/* One-shot step trace of the window remaps. Rewriting sections is where this port hangs hardest
   (core0 parked for the rewrite, a TLB flush, the guest's cycle still in flight) and when it does,
   the last step printed is the only evidence there is. Bounded: it prints once, a few lines. */
static void map_step(const char *what)
{
    static uint32_t told = 0;
    (void)what; (void)told;   /* [Z3660:MAP] boot trace disabled */
}

extern void z3660_trace_arm(const char *why, uint32_t n);   /* chipset_backend_z3660.c */
extern void z3660_openbus_trace_arm(void);                  /* armhf/vectors.c */
static void __attribute__((unused)) autoc_trace_arm(void);                           /* defined below, next to autoc_trace */

/* What the guest does with a board's WINDOW once the board is configured. The autoconfig trace
   covers the config space; this covers the window itself (registers, SCSI/floppy pages, or plain
   DRAM), which is where the guest goes the moment the base is assigned - and the place it went
   silent with nothing else to say. Armed by hand and bounded, like the bus trace. */
static uint32_t g_win_trace = 0, g_win_trace_max = 0;
/* The whole 128 MB of the RTG window, every access, reads and writes. 200 lines covered the
   first two megabytes and then went quiet, which cannot tell "the guest stopped touching the
   board" from "the log stopped listening". A full 128 MB window at guest speed floods the UART,
   so the budget is a measurement switch: 0 = off (what a running system wants), 4000000 = the
   bring-up instrument. Raise it when the question is "where does the guest go in the window". */
#define Z3660_WIN_TRACE_MAX 0u
/* ---- Register-window trace -------------------------------------------------------------
   Everything the guest does to the board's register file is decoded here and then handed to core0
   over the OCM as (offset, value). So this trace shows the value THE PORT SENDS, which is the only
   thing core0 can ever see: compare it against core0's own DSCSI lines and any disagreement - a
   different value, or an access core0 never reports at all - is the port's, not the driver's.

   Byte and word accesses are shown with the lane in place (the value as core0 receives it: the
   board has no byte/word path, so a word write to +0x2008 arrives as 0x0000xx00 with xx in its
   lane), and `size` is the guest's own access size. The ROM area (+0x6000..) is NOT traced: the
   Kickstart reads it hundreds of times and would spend the whole budget before the driver runs. */
#define Z3660_REG_TRACE_MAX 40u   /* bring-up: last accesses before a park (see z3660_trace_arm) */
static uint32_t g_reg_trace_n;
static unsigned g_reg_lane;              /* 8/16 when a byte/word access is being widened */

static void reg_trace(const char *op, uint32_t add, uint32_t value)
{
    if (add >= WIN_REG_PAGES)            /* the ROM: a register service, but not a register */
        return;
    if (g_reg_trace_n >= Z3660_REG_TRACE_MAX)
        return;
    g_reg_trace_n++;
    kprintf("[Z3660:REG] %s%u off %04x = %08x%s\n", op, g_reg_lane ? g_reg_lane : 32u,
            (unsigned)add, (unsigned)value,
            (g_reg_trace_n == Z3660_REG_TRACE_MAX) ? "  (register trace budget spent)" : "");
}

static void win_trace(const char *tag, const char *op, uint32_t add, uint32_t value,
                      const char *where)
{
    if (g_win_trace >= g_win_trace_max)
        return;
    g_win_trace++;
    kprintf("[Z3660:WIN] %s %s %06x = %08x (%s)%s\n", tag, op, (unsigned)add, (unsigned)value,
            where, (g_win_trace == g_win_trace_max) ? "  (window trace budget spent)" : "");
}

/* ---- Section map surgery ---------------------------------------------------------------
   Rewriting a section while core0 is running hangs it (the PL310 is shared), so every change is
   made with core0 parked: the dance is core0's own (Z3660_emu/src/cpu_emulator.cpp does exactly
   this around setMMU). */
static void __attribute__((unused)) z3660_map_section(unsigned sec, uint32_t descriptor)
{
    z3660_core0_hold();
    mmu_table[sec] = descriptor;
    arm_flush_cache((intptr_t)&mmu_table[sec], 4);
    asm volatile("dsb; mcr p15,0,%0,c8,c7,0; dsb; isb" :: "r"(0));   /* TLBIALL */
    z3660_core0_release();
}

/* The Z3 RAM board: guest window -> DDR 0x20000000, cached (the emulator maps both the guest
   window and the DDR backing with RAM_CACHE_POLICY; we only need the guest side, the DDR side is
   already identity-mapped for the firmware). */
static void z3660_map_z3ram_window(uint32_t guest_base)
{
    unsigned ini = (guest_base >> 20) & 0xFFFu;

    map_step("Z3RAM: hold");
    map_step(z3660_core0_hold() ? "Z3RAM: hold acked"
                                : "Z3RAM: hold NOT acked (core0 not serving?)");
    for (unsigned i = 0; i < Z3RAM_SIZE_MB; i++) {
        unsigned sec = ini + i;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (Z3RAM_DDR_BASE + (i << 20)) | MMU_FASTRAM;
    }
    map_step("Z3RAM: sections set");
    arm_flush_cache((intptr_t)mmu_table, sizeof(mmu_table));
    asm volatile("dsb; mcr p15,0,%0,c8,c7,0; dsb; isb" :: "r"(0));
    map_step("Z3RAM: flushed");
    z3660_core0_release();
#ifdef EMU68_GUEST_MMU
    /*
        The guest's MMU shadows its own page tables on top of this table. This window is not the
        guest's to shadow: its descriptor here IS the mapping (guest VA -> DDR 0x20000000), so a
        shadow would have to translate a physical address (a DDR byte) back into a guest frame -
        which the walk cannot do, and it would end up handing the abort handler a physical address
        where it expects a guest one. Reserved, the section keeps the descriptor written above and
        every access to the window takes the same path it takes today.
    */
    {
        extern void gmmu_reserve(uint32_t va, uint32_t mb);
        extern void gmmu_boot_changed(void);
        gmmu_reserve(guest_base, Z3RAM_SIZE_MB);
        gmmu_boot_changed();
    }
#endif
}

/* The RTG board: the frame buffer half of the window maps to RTG_BASE + offset (cached), the
   first two megabytes - the registers - stay trapped so every access reaches the router. */

/* Second-level table for the register megabyte (see the bounce-window note in the function):
   256 small pages of 4 KB. The bounce pages are real DDR that core0 also writes through its own
   table, where rtg_cache_policy_core0() leaves 0x18000000..0x18200000 as NORM_NONCACHE
   (Z3660_emu/src/defines.h: 0x14DE2, TEX=100 C=0 B=0, shareable). Mirror exactly that: TEX=100
   means normal non-cacheable, and TEX[2]=1 is what makes a *page* shareable (the S bit only exists
   in section descriptors), so the two cores see the same memory type. Bits[1:0] = 0b11 marks a
   small page with XN set (SCTLR.TRE = 0), AP = 11, domain 0.
   Coarse tables must be 1 KB aligned. */
#define PT_DEV_PAGE 0x00004c03u
/* Only used by the #if 0 block in z3660_map_rtg_window (the register megabyte is a single trap
   section now). Kept, not deleted, so going back to subpages is a matter of re-enabling it - the
   attribute says so to the compiler. */
static uint32_t z3660_rtg_pt[256] __attribute__((aligned(1024), unused));


/* Called from the park path (armhf/vectors.c) with the address that faulted. When the JIT parks on
   an access nothing could serve, the question is always "which descriptor did the walk see", and
   that answer is in mmu_table - so print it, with the registers the walk used, instead of leaving
   the next reader to deduce it. */
void z3660_park_dump(uint32_t far)
{
    extern void kprintf_fb(const char *fmt, ...);
    static volatile int probe_busy = 0;
    unsigned sec = (far >> 20) & 0xFFFu;
    uint32_t l1 = mmu_table[sec];
    uint32_t dacr, sctlr, dfsr, ifsr, cpsr, spsr, ttbr0, ttbcr;

    asm volatile("mrc p15,0,%0,c3,c0,0" : "=r"(dacr));
    asm volatile("mrc p15,0,%0,c1,c0,0" : "=r"(sctlr));
    asm volatile("mrc p15,0,%0,c5,c0,0" : "=r"(dfsr));
    asm volatile("mrc p15,0,%0,c5,c0,1" : "=r"(ifsr));
    asm volatile("mrs %0, cpsr" : "=r"(cpsr));
    asm volatile("mrs %0, spsr" : "=r"(spsr));      /* the mode the access came from */
    asm volatile("mrc p15,0,%0,c2,c0,0" : "=r"(ttbr0));
    asm volatile("mrc p15,0,%0,c2,c0,2" : "=r"(ttbcr));
    kprintf_fb("[Z3660:PARK] mmu: far=%08x sec=%03x l1=%08x type=%u dacr=%08x sctlr=%08x "
               "dfsr=%08x ifsr=%08x\n",
               (unsigned)far, (unsigned)sec, (unsigned)l1, (unsigned)(l1 & 3u),
               (unsigned)dacr, (unsigned)sctlr, (unsigned)dfsr, (unsigned)ifsr);
    kprintf_fb("[Z3660:PARK] mmu: cpsr=%08x (mode %02x) spsr=%08x (mode %02x) ttbr0=%08x ttbcr=%08x\n",
               (unsigned)cpsr, (unsigned)(cpsr & 0x1Fu),
               (unsigned)spsr, (unsigned)(spsr & 0x1Fu),
               (unsigned)ttbr0, (unsigned)ttbcr);
    /* The ARM state at the park, because arm_lr and reg in the PARK line have been landing outside
       the code range (0xff80xxxx-0xff81xxxx) with a different value on every boot, and the faulting
       address is not something the guest asked for - so the question is whether the PORT's own stack
       is still intact or has already run into .bss (park_dump and the other statics sit at 0xff992xxx).
       A fault address of 0 with fs=5 (translation, level 1) is a NULL dereference by ARM code, which
       is why far=0 here does NOT mean "the guest read address 0". */
    {
        /* The startup stack is `arm_stack[10240]` (armhf/start.c) and sp starts at its top, so
           anything above tmp_stack_ptr-10240 is still inside it, and sp far BELOW that low bound
           means the port has run past the array. */
        extern void *tmp_stack_ptr;                       /* armhf/start.c */
        extern uint32_t *z3660_arm_stack_low(void);
        uint32_t sp_now  = 0;
        uint32_t stk_hi  = (uint32_t)(uintptr_t)tmp_stack_ptr;
        /* Read the real low bound from the array itself. This used to subtract 10240, the size of
           the ORIGINAL Emu68 stack, after the port grew it to 256 KB - so every PARK reported a
           range 256 KB too high and 'in_stack=0 overrun=N' was measured against the wrong window.
           A wrong yardstick is worse than no yardstick: it made a valid SP look corrupt. */
        uint32_t stk_lo  = (uint32_t)(uintptr_t)z3660_arm_stack_low();
        asm volatile("mov %0, sp" : "=r"(sp_now));
        kprintf_fb("[Z3660:PARK] arm: sp=%08x stack=%08x..%08x in_stack=%u overrun=%d\n",
                   (unsigned)sp_now, (unsigned)stk_lo, (unsigned)stk_hi,
                   (unsigned)(sp_now >= stk_lo && sp_now <= stk_hi),
                   (int)((int32_t)sp_now - (int32_t)stk_lo));
        if (sp_now >= Z3660_DIAG_RESERVE_VA - 0x400000u && sp_now < Z3660_DIAG_RESERVE_VA + 0x400000u) {
            const volatile uint32_t *p = (const volatile uint32_t *)(uintptr_t)(sp_now & ~3u);
            kprintf_fb("[Z3660:PARK] arm: sp[-8..+40]: %08x %08x %08x %08x | %08x %08x %08x %08x\n",
                       (unsigned)p[-2], (unsigned)p[-1], (unsigned)p[0], (unsigned)p[1],
                       (unsigned)p[2], (unsigned)p[3], (unsigned)p[4], (unsigned)p[5]);
            kprintf_fb("[Z3660:PARK] arm: sp[+24..+56]: %08x %08x %08x %08x %08x %08x %08x %08x\n",
                       (unsigned)p[6], (unsigned)p[7], (unsigned)p[8], (unsigned)p[9],
                       (unsigned)p[10], (unsigned)p[11], (unsigned)p[12], (unsigned)p[13]);
        }
    }
    if ((l1 & 3u) == 1u) {                       /* coarse table: also show the page entry */
        uint32_t pt_pa = l1 & 0xFFFFFC00u;
        unsigned idx   = (far >> 12) & 0xFFu;
        if (pt_pa >= CORE1_LOAD_BASE && pt_pa < CORE1_LOAD_BASE + 0x00800000u) {
            const uint32_t *pt =
                (const uint32_t *)(uintptr_t)(pt_pa - CORE1_LOAD_BASE + CORE1_LINK_BASE);
            kprintf_fb("[Z3660:PARK] mmu: coarse pa=%08x idx=%02x l2=%08x\n",
                       (unsigned)pt_pa, (unsigned)idx, (unsigned)pt[idx]);
        } else {
            kprintf_fb("[Z3660:PARK] mmu: coarse pa=%08x idx=%02x (not ours, not read)\n",
                       (unsigned)pt_pa, (unsigned)idx);
        }
    }
    /* Read the faulting address from here, knowing the descriptor says it is allowed, and compare it
       with an address in the same bounce buffer that is mapped by a *section* instead of by a small
       page of the coarse table. Printing before each read says which one we were on if it faults.
       The guard stops a nested park from probing again. */
    if (!probe_busy) {
        uint32_t a_sec = far + 0x00100000u;   /* same buffer, section mapped */
        probe_busy = 1;
        kprintf_fb("[Z3660:PARK] probe: reading section-mapped %08x ...\n", (unsigned)a_sec);
        uint32_t v_sec = *(volatile uint32_t *)(uintptr_t)a_sec;
        kprintf_fb("[Z3660:PARK] probe: section-mapped %08x read %08x\n",
                   (unsigned)a_sec, (unsigned)v_sec);
        kprintf_fb("[Z3660:PARK] probe: reading page-mapped %08x ...\n", (unsigned)far);
        uint32_t v_pg = *(volatile uint32_t *)(uintptr_t)far;
        probe_busy = 0;
        kprintf_fb("[Z3660:PARK] probe: page-mapped %08x read %08x\n",
                   (unsigned)far, (unsigned)v_pg);
    } else {
        kprintf_fb("[Z3660:PARK] probe: one of the reads of %08x faulted (nested park)\n",
                   (unsigned)far);
    }
}

/* A permission fault inside the RTG window cannot come from the descriptors: the register megabyte
   is a coarse table whose register pages trap and whose bounce pages carry AP=11 with domain 0 as
   client, and the megabytes above it are sections with AP=11 too. Measured twice, with device and
   with normal non-cacheable attributes, so it is not the memory type either. The only architectural
   candidate left is that the access did not use the entry we install - a stale TLB entry - so
   invalidate the TLB and let the handler retry the instruction. Bounded and one line per attempt, so
   the log says whether it recovered or the access is genuinely refused. */
unsigned z3660_rtg_perm_retry(uint32_t far)
{
    static unsigned tries = 0;

    if (!(g_configured_z3 & 2u) || far < g_base_rtg || far >= g_base_rtg + WIN_RTG_SIZE)
        return 0;
    if (tries >= 8u)
        return 0;
    tries++;
    asm volatile("mcr p15,0,%0,c8,c7,0" :: "r"(0));    /* TLBIALL */
    asm volatile("dsb; isb");
    kprintf("[Z3660:PROT] #%u permission fault at %08x inside the RTG window: TLB invalidated, "
            "retrying\n", tries, (unsigned)far);
    return 1;
}

static void z3660_map_rtg_window(uint32_t guest_base)
{
    unsigned ini = (guest_base >> 20) & 0xFFFu;

    map_step("RTG: hold");
    map_step(z3660_core0_hold() ? "RTG: hold acked"
                                : "RTG: hold NOT acked (core0 not serving?)");
    /* The policies are core0's, from rtg_cache_policy_core0() in Z3660/src/main.c, and they are the
       same zones Z3660_emu defines in its SetTlbAttributes block (main.cpp:955-985):
         frame buffer  0x18200000..0x1C200000   write-through, shareable (RTG_FB_CACHE_POLICY_FOR_EMU)
         SOFT3D regs   0x1C200000..0x1C300000   non-cacheable
         SOFT3D RAM    0x1C300000..0x1E000000   write-back
         overlay       0x1E000000..0x1F000000   write-through (the FPGA reads it)
         audio         0x1F000000..0x1FE00000   write-through   <- was missing here
         ethernet      0x1FE00000..0x20000000   non-cacheable   <- was missing here
       Nothing the FPGA reads may sit write-back here, and the GFXData struct the driver fills before
       every op has to be visible to core0, which reads it from DDR. Both are covered by mapping the
       zones with core0's own attribute values (MMU_RTG_* in z3660_memmap.h): shareable, so the SCU
       keeps the two A9s coherent, write-through where the FPGA reads. */
    for (unsigned j = 2; j < 0x042u; j++) {                 /* frame buffer + GFXData scratch */
        unsigned sec = ini + j;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (WIN_RTG_DDR + (j << 20)) | MMU_RTG_FB;
    }
    if (ini + 0x042u < 0x1000u)                             /* SOFT3D registers: non-cacheable */
        mmu_table[ini + 0x042u] = (WIN_RTG_DDR + (0x042u << 20)) | MMU_RTG_NC;
    /* The Warp3D command ring lives at RTG_OFF_W3D_QUEUE = 0x04100800, i.e. in section 0x041, which
       the loop above maps write-through. The firmware's own note (rtg_reg_dispatch.c:171) says the
       ring only keeps up "now that its section is non-cacheable", and it has to be: core0 writes the
       consumed head into that memory and the guest reads it back to decide how far the batch ran, so
       a cached read here sees a ring that never advances and a driver that waits forever. */
    if (ini + 0x041u < 0x1000u)
        mmu_table[ini + 0x041u] = (WIN_RTG_DDR + (0x041u << 20)) | MMU_RTG_NC;
    for (unsigned j = 0x043u; j < 0x060u; j++) {            /* SOFT3D RAM: write-back */
        unsigned sec = ini + j;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (WIN_RTG_DDR + (j << 20)) | MMU_RTG_WB;
    }
    for (unsigned j = 0x060u; j < 0x070u; j++) {            /* overlay: the FPGA reads DDR */
        unsigned sec = ini + j;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (WIN_RTG_DDR + (j << 20)) | MMU_RTG_FB;
    }
    /* Audio and ethernet, as Z3660_emu maps them (main.cpp:970-974): audio uses AUDIO_CACHE_POLICY
       (write-through shares the frame buffer's value) and ethernet ETHERNET_CACHE_POLICY
       (non-cacheable). Without these any guest access to those windows was a translation fault. */
    for (unsigned j = 0x070u; j < 0x07Eu; j++) {            /* audio 0x1F0..0x1FE */
        unsigned sec = ini + j;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (WIN_RTG_DDR + (j << 20)) | MMU_RTG_FB;
    }
    for (unsigned j = 0x07Eu; j < 0x080u; j++) {            /* ethernet 0x1FE..0x200 */
        unsigned sec = ini + j;
        if (sec >= 0x1000u)
            break;
        mmu_table[sec] = (WIN_RTG_DDR + (j << 20)) | MMU_RTG_NC;
    }
    map_step("RTG: memory sections set");
    for (unsigned j = 0; j < 2; j++) {
        unsigned sec = ini + j;
        if (sec < 0x1000u)
            mmu_table[sec] = MMU_TRAP;      /* registers: emulated, never memory */
    }
    /* With autoconfig_rtg the Kickstart sees ONE Z3 board, the RTG, and the SCSI ROM comes out
       of ITS window (base + 0x6000) as a DiagArea - served through core0's SCSI register service
       (PISCSI_CMD_ROM), which is also where Z3660_emu's rtg_regs_bank takes it from. Nothing of
       the window is memory here: the first two megabytes are registers and the ROM above them is
       a register read, so both stay trapped and reach core0 over the OCM. */
    map_step("RTG: register sections trapped");
    /* ---- The bounce window, and why the register megabyte is NOT split into pages -----------
       This used to carve the first megabyte into a coarse table of 4 KB pages: 0x00-0x7F trapped
       (registers) and 0x80-0xFF real DDR (the bounce, which started at +0x80000). It cannot work:
       in a small-page descriptor TEX sits in [14:12] and AP in [11:10], and those bits are part of
       the physical page address - for a page whose PA is 0x18081xxx there is NO encoding that keeps
       AP=rw/any and TEX sane. Measured on the board: permission fault (dfsr=0x0F) on 0x50080000
       that survived eight TLBIALL retries and parked the JIT, with l2[80]=0x18084c03 (TEX=4,
       "device" plus S) and l2[81]=0x18085c03 (TEX=5).

       Z3660_emu never needs subpages: its whole 2 MB of registers is one section each way
       (main.cpp: for (i=0x180; i<0x182; i++) SetTlbAttributes(i*0x100000, NORM_NONCACHE)) and the
       accesses to those registers are served by its data abort handler - exactly what this port
       does with MMU_TRAP. So the register megabyte is a single trap section, the bounce window
       lives at +0x100000 in its own 1 MB section (core0 and the drivers use the same offset:
       SCSI_NO_DMA_ADDRESS = rtg_base + 0x100000), and no page table is involved.

       A guest buffer BELOW 0x08000000 (chip RAM) is staged there by core0 and copied by the driver
       with a plain memcpy (z3660_scsi.c: no byte swap, which is why this was never endianness). */
    if (ini + 1u < 0x1000u) {
        mmu_table[ini + 1u] = (WIN_RTG_DDR + 0x00100000u) | MMU_RTG_NC;  /* bounce, own section */
        map_step("RTG: bounce window at +0x100000 (single section)");
    }
#if 0   /* ---- OLD: register megabyte split into 4 KB pages. Kept so a future layout that needs the
           registers and the bounce inside the SAME megabyte can go back; read the note above first:
           with a PA like 0x18081xxx the small-page descriptor cannot carry AP=11 at all. */
    for (unsigned i = 0; i < 256u; i++)
        z3660_rtg_pt[i] = (i < 0x80u) ? 0u
            : ((WIN_RTG_DDR + 0x00080000u + ((uint32_t)(i - 0x80u) << 12)) | PT_DEV_PAGE);
    arm_flush_cache((intptr_t)z3660_rtg_pt, sizeof(z3660_rtg_pt));
    /* The table is walked by the MMU, which wants its PHYSICAL address; this image runs from
       the 0xff8xxxxx shadow, so the two differ by (CORE1_LOAD_BASE - CORE1_LINK_BASE). */
    if (ini + 1u < 0x1000u) {
        uint32_t pt_pa = (uint32_t)(uintptr_t)z3660_rtg_pt - CORE1_LINK_BASE + CORE1_LOAD_BASE;
        mmu_table[ini + 0u] = pt_pa | 0x00000001u;       /* coarse table, domain 0 */
        mmu_table[ini + 1u] = (WIN_RTG_DDR + 0x00100000u) | MMU_RTG_NC;  /* bounce, 2nd MB */
        map_step("RTG: bounce window mapped (0x80000..0x1FFFFF)");
    }
#endif
    arm_flush_cache((intptr_t)mmu_table, sizeof(mmu_table));
    asm volatile("dsb; mcr p15,0,%0,c8,c7,0; dsb; isb" :: "r"(0));
    map_step("RTG: flushed");
    z3660_core0_release();
    map_step("RTG: done");
#ifdef EMU68_GUEST_MMU
    /*
        Same as the Z3 RAM window above, and here it matters twice over: the first two megabytes
        are traps the RTG router serves, and above them the descriptor is guest VA -> RTG DDR. If
        the guest's MMU shadowed this window, a guest write to the frame buffer would walk to a DDR
        physical address and the abort handler would be handed that instead of the guest address it
        routes on - the picture would go nowhere. Reserved, the window keeps exactly the
        descriptors written above: trap for the registers, DDR for the buffer.
    */
    {
        extern void gmmu_reserve(uint32_t va, uint32_t mb);
        extern void gmmu_boot_changed(void);
        gmmu_reserve(guest_base & 0xFFF00000u, WIN_RTG_SIZE >> 20);
        gmmu_boot_changed();
    }
#endif
    /* From here on the guest owns the board: everything it does with the window comes through the
       trap (registers, SCSI/floppy and the boot ROM live in the first two trapped sections), so
       the window trace shows whether it reads the ROM at all and what it asks the SCSI for. */
    /* The window trace is OFF for a running system (Z3660_WIN_TRACE_MAX = 0). It is the bring-up
       instrument: raise the budget there and every access to the 128 MB window is printed, with
       its zone (regs / scsi / floppy / rom / dram). */
    g_win_trace = 0;
    g_win_trace_max = Z3660_WIN_TRACE_MAX;
    if (g_win_trace_max)
        kprintf("[Z3660:WIN] trace armed: %u accesses over the whole %u MB window\n",
                (unsigned)g_win_trace_max, (unsigned)(WIN_RTG_SIZE >> 20));
    /* Armed with a budget of ZERO: only the liveness witnesses start (the A9 timer and the loop's
       ALIVE, twenty lines each) and the noisy per-access traces stay off, because the guest is
       alive and walking the machine - a Kickstart scanning 256 MB for ROM signatures, word by word,
       takes a long while and does not need a log. Raise the number (60u, say) and add
       autoc_trace_arm() / z3660_openbus_trace_arm() / the window trace back when something else
       needs watching. */
    if (Z3660_ARM_TRACES) {
        z3660_trace_arm("the RTG board was configured", 40u);
        g_win_trace = 0;
        g_win_trace_max = 40u;
    }
}

/* ---- Who owns the chain, and the bring-up trace over it ---------------------------------------
   The two configuration windows are answered by the emulator only while it still has one of its own
   boards in the chain. Once every board core0 announced has been configured or walked past, the
   window is the machine's again and the cycle has to go out to the Amiga bus - cpu_emulator.cpp
   does exactly that on both paths (`if (((configured|shutup)&enabled)!=enabled) ... else ps_*`).
   Getting it wrong on the WRITE side is fatal when core0 enables no board of its own in that chain:
   the port ate the guest's base-assignment and shut-up writes, the hardware never learnt the base
   and never left the configuration space, so the Kickstart found the same board over and over - one
   slot further each time - and marked every one of them Bad (its Expansion Board Diagnostic). */
static int z2_chain_ours(void)
{
    return (((g_configured_z2 | g_shutup_z2) & g_z2_enabled) != g_z2_enabled);
}

static int z3_chain_ours(void)
{
    return (((g_configured_z3 | g_shutup_z3) & g_z3_enabled) != g_z3_enabled);
}

/* Read out the autoconfig state (and the canaries) for the timer's heartbeat: cfg z2/z3, shut z2/z3,
   en z2/z3, canary lo/hi. */
void z3660_autoc_state(uint32_t *o)
{
    o[0] = g_configured_z2;  o[1] = g_configured_z3;
    o[2] = g_shutup_z2;      o[3] = g_shutup_z3;
    o[4] = (uint32_t)g_z2_enabled; o[5] = (uint32_t)g_z3_enabled;
    o[6] = g_autoc_canary_lo; o[7] = g_autoc_canary_hi;
}

/* Trace of every cycle in the two windows: who answers it and with what. The guest's walk of the
   chain depends on this and on nothing else, and "answered in software" vs "handed to the machine"
   are different machines with the same address.
   Only the first sighting of each (address, value) *read* is printed: the guest walks the same
   descriptor several times (measured: ~9 identical passes over the Z3 descriptor = ~600 lines for a
   400-line cap), which is exactly what exhausted the previous build's trace before it ever reached
   the Z2 chain. Writes are always printed - they are few, and they are the handshake. */
static uint32_t g_autoc_trace = 0;
#define AUTOC_TRACE_MAX 0u

static int g_autoc_silenced = 0;
static uint32_t g_autoc_seen_a[96], g_autoc_seen_v[96], g_autoc_seen_n = 0;

static int autoc_seen_read(uint32_t a, uint32_t v)
{
    for (uint32_t i = 0; i < g_autoc_seen_n; i++)
        if (g_autoc_seen_a[i] == a && g_autoc_seen_v[i] == v)
            return 1;
    if (g_autoc_seen_n < 96u) {
        g_autoc_seen_a[g_autoc_seen_n] = a;
        g_autoc_seen_v[g_autoc_seen_n] = v;
        g_autoc_seen_n++;
    }
    return 0;
}

/* Once the traces are armed (z3660_trace_arm) the dedup goes away, because from that point on a
   REPEAT is the thing worth seeing: the guest asking for the same cycle over and over is exactly
   what a silent hang looks like from here - and the dedup would hide it. Until then it stays: the
   first walk of the chain reads the same descriptor about nine times and that alone used to burn
   the whole cap. */
static uint32_t g_autoc_armed = 0;

static void autoc_trace_arm(void)
{
    g_autoc_armed  = 1;
    g_autoc_trace  = 0;
    g_autoc_silenced = 0;
}

static void autoc_trace(const char *win, const char *op, uint32_t a, uint32_t v, const char *by)
{
    uint32_t max = 0u;   /* [Z3660:AUTOC] trace disabled */

    if (!g_autoc_armed && op[0] == 'r' && autoc_seen_read(a, v))
        return;
    if (g_autoc_trace >= max) {
        if (!g_autoc_silenced) {
            g_autoc_silenced = 1;
            kprintf("[Z3660:AUTOC] cap %u reached - further cycles are NOT printed\n",
                    (unsigned)max);
        }
        return;
    }
    g_autoc_trace++;
    kprintf("[Z3660:AUTOC] %s %s %08x = %08x  (%s) cfg=%x/%x shut=%x/%x en=%x/%x%s\n",
            win, op, a, v, by,
            g_configured_z2, g_configured_z3, g_shutup_z2, g_shutup_z3, g_z2_enabled, g_z3_enabled,
            (g_autoc_trace == max) ? " (cap reached - further cycles not printed)" : "");
}

/* ---- The autoconfig nibble tables (verbatim from cpu_emulator.cpp) ---------------------- */

static uint32_t z3660_autoc_read_z2(uint32_t address)
{
    uint32_t data = 0xFFFFFFFFu;

    switch (address & 0xFFFFu) {
        case 0x0000:                                   /* er_Type */
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1)
                data = 0xDFFFFFFFu;                    /* Zorro II, no pool link, autoboot ROM */
            break;
        case 0x0002:
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1)
                data = 0x1FFFFFFFu;                    /* 1 -> 64 kB */
            break;
        case 0x0004:                                   /* er_Product */
            data = 0xFFFFFFFFu;
            break;
        case 0x0006:
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1)
                data = 0xCFFFFFFFu;                    /* 3 -> the SCSI/floppy board */
            break;
        case 0x0008:                                   /* er_Flags */
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1)
                data = 0x7FFFFFFFu;
            break;
        case 0x000A: case 0x000C: case 0x000E:
            data = 0xFFFFFFFFu;
            break;
        case 0x0010: data = AUTOC_NIBBLE(MANUF_ID, 3); break;
        case 0x0012: data = AUTOC_NIBBLE(MANUF_ID, 2); break;
        case 0x0014: data = AUTOC_NIBBLE(MANUF_ID, 1); break;
        case 0x0016: data = AUTOC_NIBBLE(MANUF_ID, 0); break;
        case 0x0028:                                   /* er_InitDiagVec: the autoboot ROM vector */
            /* This is the Z2 reader, and the Z2 board IS the SCSI board: its ROM lives in its own
               window, so it is announced when one is loaded. */
            data = scsiboot_loaded() ? 0x9FFFFFFFu : 0xFFFFFFFFu;
            break;
        case 0x002A: case 0x002C: case 0x002E:
            data = 0xFFFFFFFFu;
            break;
        default:
            data = 0xFFFFFFFFu;
            break;
    }
    return data;
}

static uint32_t z3660_autoc_read_z3(uint32_t address)
{
    uint32_t data = 0xFFFFFFFFu;
    int z3ram = ((g_configured_z3 & 1) == 0 && (g_z3_enabled & 1) == 1);
    int rtg   = ((g_configured_z3 & 2) == 0 && (g_z3_enabled & 2) == 2);

    switch (address & 0xFFFFu) {
        case 0x0000:                                   /* er_Type */
            if (z3ram)      data = 0xAFFFFFFFu;        /* board 1: Zorro III, pool link, no ROM */
            else if (rtg)   data = scsiboot_loaded() ? 0x9FFFFFFFu : 0x8FFFFFFFu;
                                                       /* board 2 is Zorro III too (0b1001 when the
                                                          autoboot ROM is there, 0b1000 when not).
                                                          Without this branch the guest read the
                                                          SIZE nibble of 0x0100 as a type, took the
                                                          board for Zorro II and walked it away in
                                                          256 kB steps (ff000148/ff000048): one
                                                          "Bad" board per step on screen. */
            break;
        case 0x0100:                                   /* board 1's size, else board 2's */
            if (z3ram)      data = 0x4FFFFFFFu;        /* next board unrelated, 256 MB */
            else if (rtg)   data = 0x3FFFFFFFu;        /* next board unrelated, 128 MB */
            break;
        case 0x0004:
            data = 0xFFFFFFFFu;
            break;
        case 0x0104:
            if (z3ram)      data = 0xDFFFFFFFu;        /* product 2: the 256 MB Z3 RAM */
            else if (rtg)   data = 0xEFFFFFFFu;        /* product 1: the RTG          */
            break;
        case 0x0008:                                   /* er_Flags */
            if (z3ram || rtg) data = 0x8FFFFFFFu;
            break;
        case 0x0108:
            data = 0xFFFFFFFFu;                        /* inverted zero, NOT 0x8F: the merge with
                                                          0x0008 was the other half of the bug */
            break;
        case 0x000C: case 0x010C:
            data = 0xFFFFFFFFu;
            break;
        case 0x0010: data = AUTOC_NIBBLE(MANUF_ID, 3); break;
        case 0x0110: data = AUTOC_NIBBLE(MANUF_ID, 2); break;
        case 0x0014: data = AUTOC_NIBBLE(MANUF_ID, 1); break;
        case 0x0114: data = AUTOC_NIBBLE(MANUF_ID, 0); break;
        case 0x0028:                                   /* er_InitDiagVec, HIGH nibble */
            /* The config space is read as nibble PAIRS, not byte by byte: the guest reads 0x0028
               and 0x0128 for the same byte, the first giving the high nibble and the second the
               low one (see the pairs 0x0000/0x0100, 0x0004/0x0104, ... in the autoconfig trace).
               er_InitDiagVec = 0x6000 needs nibbles 6 and 0, so the HIGH nibble (0x9 = ~6) belongs
               HERE and the low one (0xF = ~0) at 0x0128 - exactly what cpu_emulator.cpp:364-365
               does.
               With them the other way round (this one all ones, 0x0128 = 0x9F) the byte came out
               as 0x06, the vector as 0x0600, and the Kickstart read base + 0x600 - a RTG register
               that answers 0 - instead of the DiagArea at base + 0x6000. That single window read
               at +0x600 was the whole mystery: it was not a RAM probe, it was the DiagArea. */
            data = scsiboot_loaded() ? 0x9FFFFFFFu : 0xFFFFFFFFu;
            break;
        case 0x0128:                                   /* er_InitDiagVec, LOW nibble */
            data = 0xFFFFFFFFu;
            break;
        case 0x002C: case 0x012C:
            data = 0xFFFFFFFFu;
            break;
        default:
            data = 0xFFFFFFFFu;
            break;
    }
    return data;
}

/* The guest writes the base it gives each board here (the Zorro "shut up" sequence). The two low
   bytes arrive in separate accesses, hence the two data holders, exactly as in the emulator. */
static void z3660_autoc_write_z2(uint32_t address, uint32_t data)
{
    static uint32_t hold1, hold2;

    switch (address & 0xFFFFu) {
        case 0x44:
            hold1 = data & 0xFF000000u;
            break;
        case 0x48:
            hold2 = (data >> 8) & 0x00FF0000u;
            data = (hold1 | hold2) & 0xFFFF0000u;
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1) {
                g_base_scsi = data;
                g_configured_z2 |= 1;
                kprintf("[Z3660] autoconfig: SCSI/floppy at %08x\n", g_base_scsi);
                /* The window is served entirely by the router (registers to core0, the rest out of
                   DDR), so its sections stay trapped - nothing to map here. */
            }
            break;
        case 0x4C:
        case 0x4E:
            if ((g_configured_z2 & 1) == 0 && (g_z2_enabled & 1) == 1)
                g_shutup_z2 |= 1;
            break;
        default:
            break;
    }
}

static void z3660_autoc_write_z3(uint32_t address, uint32_t data, int type)
{
    static uint32_t hold;

    switch (address & 0xFFFFu) {
        case 0x48:
            if (type == 0)
                hold = (data >> 8) & 0x00FF0000u;
            break;
        case 0x44:
            if (type == 0)
                data = (data & 0xFF000000u) | hold;
            else if (type == 1)
                data = data & 0xFFFF0000u;

            if ((g_configured_z3 & 1) == 0 && (g_z3_enabled & 1) == 1) {
                g_base_z3ram = data;
                g_configured_z3 |= 1;
                kprintf("[Z3660] autoconfig: Z3 RAM at %08x\n", g_base_z3ram);
                z3660_map_z3ram_window(g_base_z3ram);
            } else if ((g_configured_z3 & 2) == 0 && (g_z3_enabled & 2) == 2) {
                g_base_rtg = data & 0xFFFF0000u;
                g_configured_z3 |= 2;
                kprintf("[Z3660] autoconfig: RTG at %08x\n", g_base_rtg);
                /* Publish the window for SYSDataAbortHandler: from here on an access to the register
                   megabyte is answered straight from the abort handler instead of walking the whole
                   generic dispatch. 0 means "not placed", which keeps the old path. */
                g_z3660_rtg_page = g_base_rtg >> 16;
                /* Fill the page table the JIT indexes, so an access to the register pages goes
                   straight to the handlers instead of being range-tested in the generated code.
                   Compiled out while the bank is off (config.h): the table is still filled by
                   z3660_bank_table_init() but nothing emits a reference to it, so this only kept a
                   misleading "now table-routed" line in the boot log. */
#if defined(Z3660_JIT_BANK_RTG)
                z3660_bank_table_set_rtg(g_base_rtg, WIN_REG_PAGES);
                kprintf("[Z3660:BANK] register pages %08x..%08x now table-routed, selfcheck=%d\n",
                        g_base_rtg, g_base_rtg + WIN_REG_PAGES,
                        z3660_bank_table_selfcheck(g_base_rtg, WIN_REG_PAGES));
#endif
                /* Second half of the bisection. The RTG board is now placed for real (the guest
                   configures it at 50000000), but THIS is the part that runs when it is placed: the
                   section map for its memory, the trapped register sections, and the hold/release
                   dance with core0 around the TLB flush. With the board hidden the machine boots and
                   loads the OS from floppy, so with 0 here the difference between "the board exists"
                   and "the remap kills it" becomes a fact.
                     Z3660_RTG_REMAP 1 = remap (normal), 0 = serve the window through the trap path
                   only, exactly as it was before the remap existed. */
#define Z3660_RTG_REMAP 1
                if (Z3660_RTG_REMAP) {
                    z3660_map_rtg_window(g_base_rtg);
                } else {
                    kprintf("[Z3660:MAP] RTG: remap SKIPPED (Z3660_RTG_REMAP=0) - window stays on the trap path\n");
                    /* Arm both traces here: with the remap skipped this is the moment the guest goes
                       on to talk to the board, and the log has been ending with a single write at
                       ff000110 and no heartbeat after it. Whatever it does next - a register read,
                       a bus cycle, an open-bus access - will be named, and the LAST line will be the
                       access that never came back. */
                    if (Z3660_ARM_TRACES) {
                        z3660_trace_arm("the RTG board was placed (remap skipped)", 40u);
                        g_win_trace = 0;
                        g_win_trace_max = 40u;
                    }
                }
            }
            break;
        case 0x4C:
        case 0x14C:
            if ((g_configured_z3 & 1) == 0 && (g_z3_enabled & 1) == 1)
                g_shutup_z3 |= 1;
            else if ((g_configured_z3 & 2) == 0 && (g_z3_enabled & 2) == 2)
                g_shutup_z3 |= 2;
            break;
        default:
            break;
    }
}

/* ---- The router ------------------------------------------------------------------------
   Called by the chipset backend for every trapped access, before the bus. Returns 1 when the
   address belongs to the machine (autoconfig, a board window, the overlay) and 0 to let the
   access go to the Amiga bus. */

int z3660_board_read_32(uint32_t a, uint32_t *v)
{
    /* THE DRIVER DOES NOT COME FROM THE AUTOCONFIG CHAIN. The Kickstart finds expansion ROMs by
       scanning $E90000-$EFFFFF for the 0x4AFC signature, and the firmware puts the SCSI ROM there
       for exactly that (Z3660/src/scsi/scsi.c: ptr_dst2 = 0x00E96000). Without this the scan finds
       nothing, the machine boots and no unit ever appears - and the scan itself is the loop at
       $F80F2E that has been showing up all along. */
    if (a >= 0x00E90000u && a < 0x00F00000u) {          /* the whole expansion-ROM space */
        if (a >= 0x00E96000u && a < 0x00E96000u + SCSI_ROM_LEN) {
            *v = BE32(*(volatile uint32_t *)(uintptr_t)(SCSI_ROM_DDR + (a - 0x00E96000u)));
        } else {
            /* An empty slot. The scan walks this range word by word; letting it reach the bus would
               hand it a cycle nothing acknowledges, which the transport retries for ever. */
            *v = 0xFFFFFFFFu;
        }
        return 1;
    }
    uint32_t add;

    /* Overlay: while Gary has the ROM over $0-$7FFFF the low window answers with the ROM (the
       emulator reads it from its ROM image the same way). */
    if (g_ovl && a < 0x00080000u) {
        *v = *(volatile uint32_t *)(uintptr_t)(ROM_PHYS + a);
        return 1;
    }

    /* Autoconfig chains. OURS while one of our own boards is still in the chain; after that the
       window is either the machine's - and only if core0 actually presents boards in it - or
       nobody's at all.

       "Nobody's" is what cost the boot: in EMU68 mode core0 turns the FPGA's autoconfig OFF
       (DISABLE_RTG/256MB/SCSI_AUTOCONFIG), so a cycle handed to the bus is never acknowledged, and
       the transport retries an unacknowledged cycle for ever - the guest then never gets its bus
       cycle back and the whole machine stops dead, silently. And reading the chain AFTER it has
       been walked is exactly what the Kickstart does, so it was hit on every boot. Where nothing
       can answer, answer the way a silent chain looks: all ones, and writes vanish. */
    if (a >= 0x00E80000u && a < 0x00E90000u) {
        if (z2_chain_ours()) {
            *v = z3660_autoc_read_z2(a);
            autoc_trace("Z2", "rd", a, *v, "sw");
        } else if (g_z2_enabled) {
            *v = ps_read_32(a);              /* the machine's own chain (the FPGA presents it) */
            autoc_trace("Z2", "rd", a, *v, "bus");
        } else {
            *v = 0xFFFFFFFFu;                /* nobody's: a bus cycle here would hang us */
            autoc_trace("Z2", "rd", a, *v, "sw");
        }
        return 1;
    }
    if (a >= 0xFF000000u && a < 0xFF010000u) {
        if (z3_chain_ours()) {
            *v = z3660_autoc_read_z3(a);
            autoc_trace("Z3", "rd", a, *v, "sw");
        } else {
            *v = 0xFFFFFFFFu;                /* the Z3 chain is only ever the emulator's */
            autoc_trace("Z3", "rd", a, *v, "sw");
        }
        return 1;
    }

    /* Z3 RAM board: plain DDR (the guest window was mapped to 0x20000000 when it was configured).
       Reached only if the section map did not already take it: keep it for the un-mapped case. */
    if ((g_configured_z3 & 1) && a >= g_base_z3ram && a < g_base_z3ram + WIN_Z3RAM_SIZE) {
        *v = BE32(*(volatile uint32_t *)(uintptr_t)(Z3RAM_DDR_BASE + (a - g_base_z3ram)));
        win_trace("Z3RAM", "rd", a - g_base_z3ram, *v, "dram");
        return 1;
    }

    /* The Z2 SCSI/floppy board. */
    if ((g_configured_z2 & 1) && a >= g_base_scsi && a < g_base_scsi + WIN_SCSI_SIZE) {
        add = a - g_base_scsi;
        if (add >= WIN_BOOTROM_OFF) {
            *v = BE32(*(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + add));   /* boot ROM area */
            return 1;
        }
        if (add < 0x2000u)
            *v = sh_read_rtg((uint16_t)add);
        else if (add < 0x6000u) {
            if ((add - 0x2000u) < 0x400u || (add - 0x2000u) >= 0x600u)
                *v = sh_read_scsi((uint16_t)(add - 0x2000u));
            else
                *v = sh_read_floppy((uint16_t)(add - 0x2000u));
        }
        else if (add < 0x00080000u)
            *v = sh_read_scsi((uint16_t)(add - 0x2000u));   /* the ROM area, through core0 */
        reg_trace("rd", add, *v);
        return 1;
    }

    /* The Z3 RTG board: same register layout; the frame buffer half is memory and is mapped, so
       only the first two megabytes (the registers) should arrive here. The second megabyte (the
       SCSI/floppy register pages and the ROM at +0x6000..) is mapped to DDR when the board is
       placed, so it only comes down this path if that map did not take - keep it faithful. */
    if ((g_configured_z3 & 2) && a >= g_base_rtg && a < g_base_rtg + WIN_RTG_SIZE) {
        add = a - g_base_rtg;
        if (add < 0x2000u)
            *v = sh_read_rtg((uint16_t)add);
        else if (add < WIN_REG_PAGES) {
            /* 0x2000..0x6000 is TWO register files, exactly as Z3660_emu splits it
               (uae_emulator.cpp: `if(add<0x400||add>=0x600) read_scsi_register(add) else
               read_floppy_register(add)`): 0x2000..0x2400 SCSI and 0x2400..0x2600 floppy, the
               offset going over untouched. Without the split a floppy register is handed to
               core0's SCSI handler, which answers "Unhandled register" and returns nothing -
               measured on the first boot that got this far: the guest's PIFLP_DRIVER write at
               +0x248C came back as 134532320 and the machine reset. */
            uint16_t r = (uint16_t)(add - 0x2000u);
            if (r < 0x400u || r >= 0x600u)
                *v = sh_read_scsi(r);
            else
                *v = sh_read_floppy(r);
            reg_trace("rd", add, *v);
        }
        else if (add < WIN_BOOTROM_OFF) {
            /* +0x6000..+0x80000 is NOT memory: it is the ROM, and the firmware serves it as a
               REGISTER READ. handle_piscsi_read() (scsi.c) maps register PISCSI_CMD_ROM = 0x4000
               to z3660_scsi.rom offset 0, byte-for-byte in m68k order, and it is reachable
               through core0's SCSI service exactly like any other register. So the offset goes
               through untouched - add - 0x2000 = 0x4000 - and never as "base + (add - 0x2000)",
               which is what handed core0 a register number past the end of its map and produced
               the "no 0x4AFC" reads. Same route Z3660_emu takes
               (uae_emulator.cpp: read_scsi_register(add - 0x2000, 2)), and the reason the ROM
               needs no DDR mapping on the guest side at all. */
            *v = sh_read_scsi((uint16_t)(add - 0x2000u));
        }
        else
            *v = BE32(*(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + add));
        win_trace("RTG", "rd", add, *v,
                  add < 0x2000u ? "regs" :
                  (add < WIN_REG_PAGES ? "scsi/floppy regs" :
                  (add < WIN_BOOTROM_OFF ? "rom" : "dram")));
        return 1;
    }

    return 0;
}

int z3660_board_write_32(uint32_t a, uint32_t value)
{
    /* The expansion-ROM area is read-only: swallow writes there instead of letting them reach the
       bus (an unacknowledged cycle is retried for ever and freezes the machine). */
    if (a >= 0x00E96000u && a < 0x00E96000u + SCSI_ROM_LEN)
        return 1;
    uint32_t add;

    /* The overlay window is the ROM: Gary swallows those writes (the emulator drops everything
       below 8 MB while OVL is on, which is its own reading of the same rule). */
    if (g_ovl && a < 0x00800000u)
        return 1;

    /* The two configuration windows: ours only while one of our own boards is still in the chain.
       When it is not, return 0 - not 1 - so the caller repeats the cycle on the Amiga bus with the
       access size and address the guest actually used (a byte must stay a byte: the router is only
       ever handed an aligned, lane-shifted word here). */
    if (a >= 0x00E80000u && a < 0x00E90000u) {
        autoc_trace("Z2", "wr", a, value, z2_chain_ours() || !g_z2_enabled ? "sw" : "bus");
        if (!z2_chain_ours() && g_z2_enabled)
            return 0;                        /* the machine's own chain: repeat the cycle on the bus */
        if (z2_chain_ours())
            z3660_autoc_write_z2(a, value);
        return 1;                            /* ours, or nobody's (swallowed) */
    }
    if (a >= 0xFF000000u && a < 0xFF010000u) {
        autoc_trace("Z3", "wr", a, value, "sw");
        if (z3_chain_ours())
            z3660_autoc_write_z3(a, value, 2);
        return 1;                            /* the Z3 chain is only ever the emulator's */
    }

    if ((g_configured_z3 & 1) && a >= g_base_z3ram && a < g_base_z3ram + WIN_Z3RAM_SIZE) {
        *(volatile uint32_t *)(uintptr_t)(Z3RAM_DDR_BASE + (a - g_base_z3ram)) = BE32(value);
        win_trace("Z3RAM", "wr", a - g_base_z3ram, value, "dram");
        return 1;
    }

    if ((g_configured_z2 & 1) && a >= g_base_scsi && a < g_base_scsi + WIN_SCSI_SIZE) {
        add = a - g_base_scsi;
        if (add >= WIN_BOOTROM_OFF) {
            *(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + add) = BE32(value);
            return 1;
        }
        if (add < 0x2000u)
            sh_write_rtg((uint16_t)add, value);
        else if ((add - 0x2000u) < 0x400u || (add - 0x2000u) >= 0x600u)
            sh_write_scsi((uint16_t)(add - 0x2000u), value);
        else
            sh_write_floppy((uint16_t)(add - 0x2000u), value);
        reg_trace("wr", add, value);
        return 1;
    }

    if ((g_configured_z3 & 2) && a >= g_base_rtg && a < g_base_rtg + WIN_RTG_SIZE) {
        add = a - g_base_rtg;
        if (add < 0x2000u)
            sh_write_rtg((uint16_t)add, value);
        else if (add < WIN_REG_PAGES) {
            /* Same split as the read side: 0x2400..0x2600 is the floppy's register file
               (PIFLP_DRIVER = 0x48C, and 0x400..0x600 is the whole floppy window). */
            uint16_t r = (uint16_t)(add - 0x2000u);
            if (r < 0x400u || r >= 0x600u)
                sh_write_scsi(r, value);
            else
                sh_write_floppy(r, value);
            reg_trace("wr", add, value);
        }
        else
            *(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + add) = BE32(value);
        win_trace("RTG", "wr", add, value,
                  add < 0x2000u ? "regs" :
                  (add < WIN_REG_PAGES ? ((add - 0x2000u) < 0x400u || (add - 0x2000u) >= 0x600u
                                          ? "scsi" : "floppy") : "dram"));
        return 1;
    }

    return 0;
}

/* Where a byte or a word of a window lives: the memory-backed parts of the windows are plain DDR
   holding the m68k's big-endian layout, and the register pages are services reached through the
   32-bit router below. NULL means "not memory" (a register, the autoconfig, or not ours at all). */
static uint8_t *z3660_board_mem_ptr(uint32_t a)
{
    uint32_t add;

    if ((g_configured_z3 & 1) && a >= g_base_z3ram && a < g_base_z3ram + WIN_Z3RAM_SIZE)
        return (uint8_t *)(uintptr_t)(Z3RAM_DDR_BASE + (a - g_base_z3ram));

    if ((g_configured_z2 & 1) && a >= g_base_scsi && a < g_base_scsi + WIN_SCSI_SIZE) {
        add = a - g_base_scsi;
        if (add >= WIN_BOOTROM_OFF)
            return (uint8_t *)(uintptr_t)(WIN_RTG_DDR + add);
        return 0;                                   /* registers: services */
    }

    if ((g_configured_z3 & 2) && a >= g_base_rtg && a < g_base_rtg + WIN_RTG_SIZE) {
        /* NOTHING of this window is readable as DDR from here. Everything that reaches the router
           is, by definition, a trapped section, and 0x18000000 is a trapped guest section on this
           port: returning `WIN_RTG_DDR + add` handed back a pointer that faults on the very first
           dereference, and that fault re-enters the router (measured: the first read of the
           DiagArea at +0x6000 came back as 0xff, tagged "dram", and the autoconfig canaries were
           wrecked in the same access). The frame buffer half is MMU-mapped for the guest, so it
           never arrives here; the registers and the ROM are services, served by core0 through the
           OCM. Return 0 and let the 32-bit router below answer. */
        return 0;
    }

    return 0;
}

/* A byte or a word inside a register page is that 32-bit register read/written with the lane the
   address selects - the same convention ps_read_8/16/32 use for the Amiga bus.

   The trace in this family prints the offset INSIDE the RTG window, so it may only be called for
   an address that is in that window: these functions are on the path of every guest access, and
   `a - g_base_rtg` on a chipset access ($DFF09A, $B0BFD900) wraps into a plausible-looking small
   number - which is how the log came to label the Kickstart's INTENA/POTGO writes as RTG. */
static int rtg_in_window(uint32_t a)
{
    return (g_configured_z3 & 2) && a >= g_base_rtg && a < g_base_rtg + WIN_RTG_SIZE;
}

int z3660_board_read_8(uint32_t a, uint32_t *v)
{
    uint8_t *p = z3660_board_mem_ptr(a);
    uint32_t w;

    if (p) {
        *v = *p;
        if (rtg_in_window(a)) win_trace("RTG", "rd8 ", a - g_base_rtg, *v, "dram");
        return 1;
    }
    g_reg_lane = 8;                     /* tell the register trace the guest's access size */
    int ok = z3660_board_read_32(a & ~3u, &w);
    g_reg_lane = 0;
    if (!ok)
        return 0;
    *v = (w >> (24 - 8 * (a & 3u))) & 0xFFu;
    if (rtg_in_window(a)) win_trace("RTG", "rd8*", a - g_base_rtg, *v, "lane of the long above");
    return 1;
}

int z3660_board_read_16(uint32_t a, uint32_t *v)
{
    uint8_t *p = z3660_board_mem_ptr(a);
    uint32_t w;

    if (p) {
        *v = (a & 1u) ? (((uint32_t)p[0] << 8) | p[1])
                      : BE16(*(volatile uint16_t *)(uintptr_t)p);
        if (rtg_in_window(a)) win_trace("RTG", "rd16", a - g_base_rtg, *v, "dram");
        return 1;
    }
    g_reg_lane = 16;
    int ok = z3660_board_read_32(a & ~3u, &w);
    g_reg_lane = 0;
    if (!ok)
        return 0;
    *v = (a & 2u) ? (w & 0xFFFFu) : ((w >> 16) & 0xFFFFu);
    if (rtg_in_window(a)) win_trace("RTG", "rd16*", a - g_base_rtg, *v, "lane of the long above");
    return 1;
}

int z3660_board_write_8(uint32_t a, uint32_t value)
{
    uint8_t *p = z3660_board_mem_ptr(a);

    if (p) {
        *p = (uint8_t)value;
        if (rtg_in_window(a)) win_trace("RTG", "wr8 ", a - g_base_rtg, value, "dram");
        return 1;
    }
    /* No read-modify-write: the register services are written with the lane in place, exactly as
       ps_write_8 does for the bus (a read could have side effects). */
    if (rtg_in_window(a)) win_trace("RTG", "wr8*", a - g_base_rtg, value, "lane write");
    g_reg_lane = 8;
    int ok = z3660_board_write_32(a & ~3u, (value & 0xFFu) << (24 - 8 * (a & 3u)));
    g_reg_lane = 0;
    return ok;
}

int z3660_board_write_16(uint32_t a, uint32_t value)
{
    uint8_t *p = z3660_board_mem_ptr(a);

    if (p) {
        if (a & 1u) {
            p[0] = (uint8_t)(value >> 8);
            p[1] = (uint8_t)value;
        } else {
            *(volatile uint16_t *)(uintptr_t)p = BE16((uint16_t)value);
        }
        if (rtg_in_window(a)) win_trace("RTG", "wr16", a - g_base_rtg, value, "dram");
        return 1;
    }
    if (a & 1u) {                                   /* odd: two byte writes, as ps_write_16 */
        (void)z3660_board_write_8(a, (value >> 8) & 0xFFu);
        (void)z3660_board_write_8(a + 1, value & 0xFFu);
        return 1;
    }
    if (rtg_in_window(a)) win_trace("RTG", "wr16*", a - g_base_rtg, value, "lane write");
    g_reg_lane = 16;
    int ok = z3660_board_write_32(a & ~3u, (a & 2u) ? (value & 0xFFFFu)
                                                  : ((value & 0xFFFFu) << 16));
    g_reg_lane = 0;
    return ok;
}

/* ---- Overlay -----------------------------------------------------------------------------
   The emulator watches the guest writing Gary's OVL bit through CIA-A's port A and remaps its low
   window when the bit clears. For us the low window stays trapped either way (chip RAM is on the
   Amiga bus); what the flag decides is whether the router answers $0-$7FFFF with the ROM. */
void z3660_board_ovl_write(uint32_t address, uint32_t value)
{
    if (address != 0x00BFE001u)
        return;

    int ovl = (int)(value & 1u);
    if (ovl != g_ovl) {
        g_ovl = ovl;
        kprintf("[Z3660] OVL=%d: %s\n", g_ovl,
                g_ovl ? "$0-$7FFFF answers with the ROM" : "$0-$7FFFF is chip RAM (over the bus)");
    }
}

/* ---- Life cycle -------------------------------------------------------------------------- */

void z3660_boards_init(void)
{
    /* The page table the JIT will index must be complete before the first guest instruction runs.
       It lives in .bss, so it starts as zeroes, and a zero entry is not "unset" - it is a load from
       address 0. Filling it here, at core-1 boot, is the one moment that is guaranteed to precede
       the guest. z3660_bank_table_set_rtg() later repoints only the window's pages. */
    z3660_bank_table_init();

    g_z2_enabled = sh_read(SH_z2_enabled);
    g_z3_enabled = z3660_z3_mask(sh_read(SH_z3_enabled));

    /* The SCSI/floppy board is a ZORRO II board, and its ROM lives in the Z2 space ($E96000 is
       board base + 0x16000): with no Z2 board in the chain the Kickstart never looks there, which
       is what three traces showed - not one read of the ROM anywhere in the boot. core0 reports
       z2_enabled = 0 because in emu mode the FPGA's autoconfig is off, so the port presents the
       board itself (it owns that chain: reads and writes are answered in software, never passed
       to the bus). */
#define Z3660_FORCE_Z2 0
    if (Z3660_FORCE_Z2 && g_z2_enabled == 0) {
        g_z2_enabled = 1;
        kprintf("[Z3660] presenting the SCSI/floppy board as Zorro II (core0 said 0)\n");
    }
    kprintf("[Z3660] boards core0 offers: Z2 %08x, Z3 %08x\n", g_z2_enabled, g_z3_enabled);

}

/* Called by the runtime on every guest reset (and at boot). The boards have to be walked again
   from scratch: the guest will reconfigure them and hand us the bases anew. */
/* ---- WHAT THE GUEST IS TOLD THIS MACHINE HAS ---------------------------------------------
   Bit 0 of the Z3 mask is the Z3 RAM board, bit 1 is the RTG. Applied in BOTH places that read
   the mask from core0 - boards_init() at boot and boards_reset() on every guest reset - because
   masking only the first one is useless: the reset re-reads it and the second board comes back
   (measured: the mask line printed 1 and the chain still placed the RTG, with `en=0/3` in the
   traces).
     Z3660_Z3_BOARDS 3 = both (normal), 1 = Z3 RAM only, 0 = no Z3 boards at all. */
#define Z3660_Z3_BOARDS 3

static uint32_t z3660_z3_mask(uint32_t raw)
{
    uint32_t masked = raw & Z3660_Z3_BOARDS;

    if (Z3660_Z3_BOARDS != 3)
        kprintf("[Z3660] Z3 boards masked to %08x for this test (Z3660_Z3_BOARDS=%d, core0 said %08x)\n",
                masked, Z3660_Z3_BOARDS, raw);
    return masked;
}

void z3660_boards_reset(void)
{
    g_configured_z2 = g_configured_z3 = 0;
    g_shutup_z2 = g_shutup_z3 = 0;
    g_base_scsi = g_base_rtg = g_base_z3ram = 0;
    g_ovl = 1;
    g_z2_enabled = sh_read(SH_z2_enabled);
    g_z3_enabled = z3660_z3_mask(sh_read(SH_z3_enabled));
    if (Z3660_FORCE_Z2)
        g_z2_enabled |= 1;                          /* the SCSI board is ours to present */
}

/* ---- Fast path from the data-abort handler ------------------------------------------------

   The RTG window's FIRST MEGABYTE is MMU_TRAP: every guest access to it faults. Today the abort
   goes through the whole generic dispatch in SYSDataAbortHandler (decode the faulting instruction,
   is_chipset_region(), the RAM/ROM/overlay tests, then the seam router) before it finally reaches
   these same services. That dispatch is the cost that makes register access feel slow.

   The handler can call straight in instead - the same shape the port already uses for ZZ9000 and
   uaesnd - as long as it knows the window's base and can reach the services. Both are file-static
   here, hence these exports. Nothing else changes: the access still faults in the GENERATED
   code, which is where the JIT expects it, and the handler still writes the value into the guest's
   own register through dabt_reg_set().

   The whole first megabyte is served, not just the 8 KB of registers, because the fault is paid
   either way and the dispatch below is what costs: the SCSI/floppy register files, the boot ROM
   (which the firmware serves as a REGISTER read, see z3660_board_read_32) and the DDR tail all
   answer here exactly as they do in z3660_board_read_32/z3660_board_write_32.

   The split is copied from z3660_board_read_32() and must stay in step with it:
       +0x0000..+0x2000   RTG registers            sh_read_rtg(off)
       +0x2000..+0x6000   SCSI +0x000/0x2000.., floppy +0x400..0x5FF
       +0x6000..+0x80000  boot ROM                 sh_read_scsi(off - 0x2000)
       +0x80000..+0xFFFFF plain DDR                WIN_RTG_DDR + off
   Only the last one needs more than 16 bits, which is why these take a uint32_t offset and the
   `(uint16_t)` casts happen at the point of call and nowhere earlier.

   `page` is the window's base shifted down to a page number, published at autoconfig, so the
   handler's test is a single `cmp r3, r2, lsr #16` with no temporary register. 0xFFFFFFFF means
   "not placed yet" and can never match a real address; 0 would have been wrong, because page 0 is
   legitimate chip RAM. */
volatile uint32_t g_z3660_rtg_page = 0xFFFFFFFFu;

uint32_t z3660_rtg_dabt_read(uint32_t off)
{
    if (off < 0x2000u)
        return sh_read_rtg((uint16_t)off);
    if (off < 0x6000u) {
        uint16_t r = (uint16_t)(off - 0x2000u);
        return (r < 0x400u || r >= 0x600u) ? sh_read_scsi(r) : sh_read_floppy(r);
    }
    if (off < 0x80000u)
        return sh_read_scsi((uint16_t)(off - 0x2000u));      /* the ROM, as a register read */
    return BE32(*(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + off));
}

void z3660_rtg_dabt_write(uint32_t off, uint32_t v, uint32_t size)
{
    if (off < 0x2000u) {
        /* The order Z3660_emu uses (uae_emulator.cpp:575): put the word in the card's register
           memory from THIS side first, then notify core0. The card's handlers read their arguments
           back from that memory, so with the store only ever happening inside core0 the register
           file is stale for as long as core0 is busy - and that is a whole class of behaviour
           difference, not a matter of speed. Longwords only: a byte or a word would have to be
           placed in the right half, and that needs the size-specific order which core0 already
           knows. Longwords are what the 3D and blitter paths use. */
        if (size == 2u)
            *(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + (off & 0x1FFFFCu)) = BE32(v);
        if (off == 0x180u || off == 0x354u)     /* BLITTER_DMA_OP, W3D_OP: the card reads memory */
            l1_dcache_flush_all();
        sh_write_rtg((uint16_t)off, v);
    }
    else if (off < 0x6000u) {
        uint16_t r = (uint16_t)(off - 0x2000u);
        if (r < 0x400u || r >= 0x600u) sh_write_scsi(r, v);
        else                           sh_write_floppy(r, v);
    }
    else if (off < 0x80000u)
        sh_write_scsi((uint16_t)(off - 0x2000u), v);
    else
        *(volatile uint32_t *)(uintptr_t)(WIN_RTG_DDR + off) = BE32(v);
}

