/*
    Copyright © 2026 Ruben Aparicio (@raparici)

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

/* Z3660: the transport to the real Amiga bus (Agnus, Denise, Paula, Gary and the Zorro boards of
   the A4000 - there is no chipset in the FPGA on this board, unlike the MiSTer) plus the IPL and
   reset lines the CPLD drives.

   The m68k addresses the section map leaves trapped end up in the data abort handler
   (src/armhf/vectors.c), which calls the ps_* functions below. Same contract as the DE10-Nano's
   seam backend (src/pistorm/chipset_backend_axi.c), completely different hardware underneath:

     - the bus is the Z3660's AXI slave on GP1 (Z3660_AXI_BASE) with a command/ack handshake:
       REG2 = address, REG3 = write data, REG4 = command (0x11 | direction | size, bit 4 = pipe
       busy, bit 31 = force), REG5 = ack (0 = still running, 0x80000000 = a previous WRITE is
       still in flight, 1 = done, 2 = bus error), REG7 = read data;
     - IPL comes on three MIO pins (0 = bit0, 9 = bit1, 12 = bit2) and the A4000's reset line on
       MIO 10, both read from the GPIO input register;
     - bus mastership is core0's business: it requests it before releasing this core.

   Every line of the cycle - the order of the register writes, the two-step read timeout, the
   deferred write ack, the NOP pacing knob - is taken from the working Core 1 emulator
   (z3660_dev/Z3660_emu/src/cpu_emulator.cpp, the arm_read_amiga_ / arm_write_amiga_ families with
   READ_THROUGH_REGS / WRITE_THROUGH_REGS, which is the path that build really uses) and from
   main.cpp's ipl_main_read(). It was tuned against the real board for years: do not "improve" the
   timeouts or reorder the writes without measuring.

   ENDIANNESS, the one thing that did change here: this core is BE8 and the emulator was LE, but
   the cycle itself is endian-neutral. The FPGA hands back (and takes) the *aligned 32-bit word*
   of the m68k's big-endian layout in the register - the byte at the base address in bits[31:24],
   then [23:16], [15:8], [7:0] - which is what arm_read_amiga_byte/word/long expect and what the
   ps_* lane arithmetic below (address & 3, shifts and masks) selects. That arithmetic is the same
   on a BE8 host: it works on a numeric value, not on memory. Only the *register* accesses to the
   AXI slave go through rd32le/wr32le, because the IP is little-endian.

   STATE: transport live, IPL/reset live. Missing: the software autoconfig of the Z3660's boards
   (phase 4). See z3660_dev/.hermes/plans/. */

#include <stdint.h>

#include "support.h"
#include "M68k.h"            /* struct M68KState, for the guest PC in the fault report */
#include "z3660_memmap.h"
#include "z3660_shared.h"

/* boards_z3660.c: a word out of the boot ROM as core0 holds it (bring-up comparison only). */
extern uint32_t z3660_rom_word(uint16_t off);

/* ---- AXI slave registers (Z3660_emu/src/main.h) ---- */
#define REG0   0x00   /* discrete outputs: FPGA_RESET, MAPROM, AUTOCONFIG_BOOT_EN, CPU_RAM...  */
#define REG2   0x08   /* address          */
#define REG3   0x0C   /* data             */
#define REG4   0x10   /* command          */
#define REG5   0x14   /* ack / bus error  */
#define REG6   0x18   /* bank = addr[31:24] (only used by the quadrant path)                   */
#define REG7   0x1C   /* read data        */
#define REG8   0x20

#define WRITE_ (0 << 1)
#define READ_  (1 << 1)
#define LONG_  (0 << 2)
#define BYTE_  (1 << 2)
#define WORD_  (2 << 2)

#define CMD_BASE        0x11u          /* command word: 0x11 | direction | size                */
#define CMD_PIPE_BUSY   (1u << 4)      /* REG4: the command pipe has not drained               */
#define CMD_FORCE       0x80000000u    /* REG4 bit 31: force the ARM state machine out         */

#define ACK_RUNNING     0u             /* REG5: cycle not retired yet                          */
#define ACK_WR_PENDING  0x80000000u    /* REG5: a posted write is still in flight              */
#define ACK_OK          1u
#define ACK_BUS_ERROR   2u

#define REG(r)   (Z3660_AXI_BASE + (r))

/* ---- Instrumentation of every hardware access ------------------------------------------------
   The emulator stopping dead with no message is the worst kind of failure: it says nothing about
   which access never came back. So every access to the FPGA registers and to the GPIO is counted,
   and the FIRST access to each register (and the first few GPIO reads) is printed - one line per
   register, not one per access, so it cannot flood. The last line printed before the stall is then
   the access that hung. */
static uint32_t g_reg_seen_rd, g_reg_seen_wr;   /* bitmask: 1 << (offset >> 2) */

/* One-line-per-register tracing of the FPGA registers and the GPIO. It is the first thing to turn
   back on when an access stalls, and it is off by default: on a booting guest those "first access"
   lines are noise, and the log has to stay readable for the autoconfig trace. */
#define Z3660_HW_TRACE 0

static inline void write_reg(uint32_t r, uint32_t v)
{
    uint32_t bit = 1u << (r >> 2);
    if (!(g_reg_seen_wr & bit)) {
        g_reg_seen_wr |= bit;
#if Z3660_HW_TRACE
        kprintf("[Z3660:HW] first wr reg%02x = %08x\n", r, v);
#endif
    }
    wr32le(REG(r), v);
}

static inline uint32_t read_reg(uint32_t r)
{
    uint32_t v   = rd32le(REG(r));
    uint32_t bit = 1u << (r >> 2);
    if (!(g_reg_seen_rd & bit)) {
        g_reg_seen_rd |= bit;
#if Z3660_HW_TRACE
        kprintf("[Z3660:HW] first rd reg%02x -> %08x\n", r, v);
#endif
    }
    return v;
}

/* Timeouts, verbatim from cpu_emulator.cpp: the DTACK of a real Amiga can stall many bus cycles,
   so these are not "long enough to be safe" numbers, they are the measured ones. */
#define WAIT_TIMEOUT     1000000L
#define WAIT_TIMEOUT2    2500000L      /* the read retry before the state machine is forced out */
#define WAIT_TIMEOUT_PIPE 10000000L

#define NOP asm volatile("nop")

static volatile uint32_t g_timeouts, g_bus_errors;

/* ---- Undecoded space: the guest's Zorro III / high addresses that no board answers -----------------
   Taken from the emulator that works (Z3660_emu/src/cpu_emulator.cpp, not_decode() and the
   no_decode_table in front of it): a range with nothing behind it is answered HERE, without a bus
   cycle. Without this every access to empty space pays the full AXI handshake and comes back as
   ACK_BUS_ERROR, and a guest that probes memory (exec walking its board list) does it again and
   again - which is what turns a boot into a crawl after the first fault, and what makes the bus-error
   report repeat itself with a different address each time.

   Two mechanisms, exactly as the emulator has them:
     - a fixed list of ranges that are never decoded (the Zorro III window above the boards, the
       upper half of the address space);
     - a learned list: the first block that comes back as ACK_BUS_ERROR is remembered and served
       locally from then on (make_dummy_address_bank / no_decode_table there).
   A read returns 0xFFFFFFFF and a write is dropped, which is what dmmy_bank does (dummy_read /
   dummy_write). */
#define UNDEC_BLOCKS 256

static uint16_t g_undec_block[UNDEC_BLOCKS];    /* address >> 16, learned from ACK_BUS_ERROR */
static uint32_t g_undec_count;

/* The ranges the emulator hardcodes. Its own comment marks the ones that are commented out there
   (mobo RAM $01000000-$08000000) - those stay out here too: on this board that is Z3 RAM space. */
static inline int undecoded_range(uint32_t a)
{
    return (a >= 0x10000000u && a < 0x40000000u) ||   /* Zorro III with no board  */
           (a >= 0x80000000u && a < 0xFF000000u) ||   /* nothing the guest may use */
           (a >= 0xFF010000u) ||                      /* above the autoconfig chain */
           (a >= 0x00C00000u && a < 0x00DC0000u) ||   /* board space, undecoded     */
           (a >= 0x00B80000u && a < 0x00BF0000u);     /* CIA window, undecoded      */
}

static inline int undecoded_block(uint32_t a)
{
    uint16_t b = (uint16_t)(a >> 16);

    for (uint32_t i = 0; i < g_undec_count; i++)
        if (g_undec_block[i] == b)
            return 1;
    return 0;
}

/* The guest's own RAM is never "undecoded". A bus error there is a real fault - a cycle that should
   never have reached the Amiga bus - not empty space, and remembering it is catastrophic: every
   later access, instruction fetches included, answers open bus with no bus cycle at all. That is
   exactly what happened with 0x08300000: one misrouted cycle blacklisted the 64 KB block the
   driver's own code lives in, and the guest then spent 99% of its time executing 0xFFFF from it
   while the demo crawled at 3 FPS. */
static inline int guest_ram(uint32_t a)
{
    return (a < 0x00200000u) ||                        /* chip RAM                    */
           (a >= 0x08000000u && a < 0x10000000u) ||    /* CPU board RAM (128 MB)      */
           (a >= 0x40000000u && a < 0x50000000u);      /* Z3 RAM window               */
}

static inline int undecoded(uint32_t a)
{
    return undecoded_range(a) || (g_undec_count != 0u && undecoded_block(a) && !guest_ram(a));
}

/* Remember the block a failing cycle came from, so the next access to it costs nothing. The
   threshold is the emulator's: below 1 MB a bus error is a real problem (chip RAM), not empty space,
   and remembering it there would hide it. */
static inline void undecoded_learn(uint32_t a)
{
    if (a <= 0x00100000u || guest_ram(a))
        return;
    if (undecoded_range(a) || undecoded_block(a))
        return;
    if (g_undec_count < UNDEC_BLOCKS) {
        g_undec_block[g_undec_count++] = (uint16_t)(a >> 16);
        kprintf("[Z3660] undecoded: $%04x0000-%04xFFFF has no board - served locally from now on\n",
                (unsigned)(a >> 16), (unsigned)(a >> 16));
    }
}


/* The address of the last write issued: the write ack is deferred, and the next READ has to
   retire it before it can trigger (cpu_emulator.cpp does exactly this). */
static uint32_t g_last_write_address = 0xffffffffu;

/* Bus pacing: core0 publishes, in the SHARED struct, how many NOPs to wait between polls of the ack
   (the "nops" fields, measured on the board by mobotest.c and kept in shared->nops_read/write). The
   emulator honours BOTH: NOPX_READ in its read ack wait and NOPX_WRITE in its write ack wait. This
   port used to apply only the read one, with a comment claiming the emulator never used the write
   value - it does (cpu_emulator.cpp, NOPX_WRITE).

   FLOOR: the values core0 publishes are whatever mobotest measured or the operator typed in the
   console menu; main.c does not initialise them, so they can be 0. Polling the ack with zero spacing
   samples the ack before the FPGA has finished, which shows up as a data bit that is sometimes lost
   and sometimes not - bits 9, 10 and 11 have been seen. The floor is what the port will never go
   below, whatever SHARED says.

   Default is now 0, i.e. obey SHARED alone, because that is exactly what Z3660_emu does with the
   same FPGA registers and the same board - its NOPX_READ/NOPX_WRITE loops are empty with a
   `read pacing: 0 nops` shared block, and its demos are perfect. The old floor of 40 came from a
   bring-up state of this port that also carried a debug snapshot (bus_probe) inside the hot path,
   which is now gone; if garbage pixels ever show up, -DZ3660_NOPS_FLOOR=40 puts it back. */
#ifndef Z3660_NOPS_FLOOR
#define Z3660_NOPS_FLOOR 0
#endif

static inline uint32_t nops_for(unsigned off)
{
    uint32_t n = sh_read(off);

    return (n < (uint32_t)Z3660_NOPS_FLOOR) ? (uint32_t)Z3660_NOPS_FLOOR : n;
}

static inline void nopx_read(void)
{
    for (uint32_t i = nops_for(SH_nops_read); i > 0; i--)
        NOP;
}

static inline void nopx_write(void)
{
    for (uint32_t i = nops_for(SH_nops_write); i > 0; i--)
        NOP;
}

/* ---- The cycle ---------------------------------------------------------------------------- */

static inline void wait_pipe_empty(void)
{
    long timeout = WAIT_TIMEOUT_PIPE;
    int forced = 0;

    while (read_reg(REG4) & CMD_PIPE_BUSY) {
        nopx_write();          /* the write side's spacing: this wait is only ever the pipe draining */
        if (--timeout <= 0) {
            /* As in cpu_emulator.cpp: pulse bit 31 to kick the state machine and try again. There
               it retries for ever; here the retries are capped, because this runs inside the data
               abort handler and a silent endless loop would hang the emulator with no trace. */
            uint32_t reg4 = read_reg(REG4);
            write_reg(REG4, CMD_FORCE | reg4);
            kprintf("[Z3660] wait_pipe_empty timeout (%08x), forcing the pipe\n", reg4);
            write_reg(REG4, reg4);
            if (++forced >= 8)
                return;
            timeout = WAIT_TIMEOUT_PIPE;
        }
    }
}

static inline void wait_write_ack(void)
{
    long timeout = WAIT_TIMEOUT_PIPE;

    while (read_reg(REG5) == ACK_WR_PENDING && --timeout)
        nopx_write();
    if (timeout <= 0) {
        uint32_t reg4 = read_reg(REG4);
        write_reg(REG4, CMD_FORCE | reg4);
        g_timeouts++;
        kprintf("[Z3660] wait_write_ack timeout at %08x\n", g_last_write_address);
        write_reg(REG4, reg4);
    }
}

static void wait_read_ack(uint32_t address, int size)
{
    long timeout = WAIT_TIMEOUT;

    do {
        nopx_read();
    } while (read_reg(REG5) == ACK_RUNNING && --timeout > 0);

    if (timeout <= 0 && read_reg(REG5) == ACK_RUNNING) {
        /* Second chance with the longer timeout, then force the cycle out and carry on: the
           emulator's policy was to note the address as undecoded and skip it next time, which is
           an interpreter trick that has no place here (our trap/no-trap comes from the section
           map). We only count and report it. */
        timeout = WAIT_TIMEOUT2;
        do {
            nopx_read();
        } while (read_reg(REG5) == ACK_RUNNING && --timeout > 0);

        if (timeout <= 0) {
            g_timeouts++;
            if (g_timeouts <= 8)
                kprintf("[Z3660] read ack timeout: %s at %08x (ack %08x) - forcing the cycle\n",
                        size == 0 ? "byte" : (size == 1 ? "word" : "long"), address, read_reg(REG5));
            write_reg(REG4, CMD_FORCE | 1u);
        }
    }
}

/* A real bus error (the A4000's BERR) would raise the m68k's bus-error exception; the emulator
   only reported it in a printf that the build had #defined away, and the guest never saw an
   exception. Kept the same (no exception) but counted, because on bring-up a bus error tells you
   exactly which address does not answer. */
#if 1 /* Z3660_BERR_DUMP: always on - the build must not depend on -D flags */
/* Guest Fast RAM and the Z3 board are identity-mapped on this core, so a structure at one of these
   addresses can be read here with no handshake. Everything else (the RTG window above $50000000, the
   trapped Zorro II/III sections) would re-enter the router from inside the report and is not read. */
static inline int berr_readable(uint32_t a)
{
    return (a >= 0x08000000u && a < 0x10000000u) || (a >= 0x40000000u && a < 0x50000000u);
}

/* Four longs, big-endian, on one short line with a fixed label: core0's outbyte() gives up on the
   console lock after its guard, so long lines arrive cut in the middle of some other core's output. */
static void berr_row(uint32_t base, uint32_t off)
{
    uint32_t a = (base + off) & ~3u;

    if (!berr_readable(a) || !berr_readable(a + 12u)) {
        kprintf("[Z3660] %08x+%02x: n/a\n", (unsigned)base, (unsigned)off);
        return;
    }
    kprintf("[Z3660] %08x+%02x: %08x %08x %08x %08x\n", (unsigned)base, (unsigned)off,
            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 0u)),
            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 4u)),
            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 8u)),
            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 12u)));
}
#endif

static inline void check_bus_error(uint32_t ack, uint32_t address)
{
    if (ack == ACK_BUS_ERROR) {
        g_bus_errors++;
        /* Learn it: the next access to this block is answered locally. This is the emulator's
           make_dummy_address_bank, and it is what keeps a guest that probes empty memory from paying
           a bus cycle (and printing a fault) for every probe. */
        undecoded_learn(address);
        if (g_bus_errors <= 8) {
            /* The address alone is not enough once the guest starts following corrupted
               pointers: 0x2C790000 is Z3 space with no board behind it, and the question is
               what the guest was doing. The m68k PC says where it was, the last SCSI register
               says which unit/command was in flight (0x08 = PISCSI_CMD_DRVNUM, so its value is
               the unit number). `from` is the unit that ran BEFORE, which is the code that made
               the jump when PC == address. */
            extern volatile uint32_t g_z3660_last_scsi_reg, g_z3660_last_scsi_val;
            extern volatile uint32_t g_dispatch_prev;   /* g_dispatch_pc is only written */
            extern struct M68KState *__m68k_state;
            struct M68KState *m = __m68k_state;
            uint32_t pc = m ? BE32(m->PC) : 0u;
            kprintf("[Z3660] bus error at %08x (m68k PC=%08x, from=%08x, last scsi reg %03x = %08x)%s\n",
                    address, (unsigned)pc, (unsigned)g_dispatch_prev,
                    (unsigned)g_z3660_last_scsi_reg, (unsigned)g_z3660_last_scsi_val,
                    (g_dispatch_prev == pc) ? "  <- JUMP INTO NOWHERE" : "");
            /* The walker's table, AT THE FAULT and not at boot: the walker is
               `lea (a0, d1*4), a0` / `move.l (a0), d1`, so D1 is the entry and A0 is the table,
               and the faulting address is A0 + D1*4. [DIAG:9]/[DIAG:A] already showed that
               0x08430010 holds 68k opcodes and that its first long IS the bad pointer - so the
               question is whether the table was ALREADY code at fault time (the guest's structure
               is wrong) or whether A0 moved (the walker is reading somewhere else now).
               A0 and the table are in Fast RAM, which is identity mapped here: no handshake. */
            if (m && g_bus_errors <= 2u) {
                uint32_t a0 = BE32(m->A[0].u32);
                uint32_t d1 = BE32(m->D[1].u32);
                uint32_t base = a0 + (d1 & 0xFFFFu) * 4u;
                kprintf("[Z3660] walk: A0=%08x D1=%08x -> entry %08x (fault %08x)\n",
                        (unsigned)a0, (unsigned)d1, (unsigned)base, (unsigned)address);
                for (int r = 0; r < 4; r++) {
                    uint32_t a = base + (uint32_t)r * 16u;
                    if (!berr_readable(a) || !berr_readable(a + 12u))
                        break;
                    kprintf("[Z3660] walk+%02x: %08x %08x %08x %08x\n", (unsigned)(r * 16),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 0u)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 4u)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 8u)),
                            (unsigned)BE32(*(volatile uint32_t *)(uintptr_t)(a + 12u)));
                }
            }
            /* Once, on the first fault: the whole 68k register file. A jump to a bogus address
               always leaves the target in one of the address registers, and whatever structure it
               was read from still shows in the others. */
            if (g_bus_errors == 1 && m) {
                uint32_t a1 = BE32(m->A[1].u32);
                kprintf("[Z3660] 68k D0=%08x D1=%08x D2=%08x D3=%08x\n",
                        (unsigned)BE32(m->D[0].u32), (unsigned)BE32(m->D[1].u32),
                        (unsigned)BE32(m->D[2].u32), (unsigned)BE32(m->D[3].u32));
                kprintf("[Z3660] 68k D4=%08x D5=%08x D6=%08x D7=%08x\n",
                        (unsigned)BE32(m->D[4].u32), (unsigned)BE32(m->D[5].u32),
                        (unsigned)BE32(m->D[6].u32), (unsigned)BE32(m->D[7].u32));
                kprintf("[Z3660] 68k A0=%08x A1=%08x A2=%08x A3=%08x\n",
                        (unsigned)BE32(m->A[0].u32), (unsigned)a1,
                        (unsigned)BE32(m->A[2].u32), (unsigned)BE32(m->A[3].u32));
                kprintf("[Z3660] 68k A4=%08x A5=%08x A6=%08x A7=%08x PC=%08x SR=%04x\n",
                        (unsigned)BE32(m->A[4].u32), (unsigned)BE32(m->A[5].u32),
                        (unsigned)BE32(m->A[6].u32), (unsigned)BE32(m->A[7].u32),
                        (unsigned)pc, (unsigned)BE16(m->SR));
                /* A2 is not a driver base in general (that dump was written while chasing the floppy
                   driver's Resident and it now just prints whatever the faulting handler had in A2),
                   so the memory dump is gone: the register set, PC, `from` and the last SCSI
                   register are the useful part. */

                /* A1 and the RTG window behind it, recorded rather than printed: on the console
                   core 0 shares with us these lines were the ones that vanished, so the first fault
                   leaves them in the diagnostics mailbox (z3660_memmap.h) and the boot summary
                   prints them. A1 is the SCSI driver's node packet ("Z3660_SCSI\n" at +0), and
                   A1+0x40000 is where the driver's own window starts - the same 1 MB the guest maps
                   for the board. If the window reads zero with the packet intact, the guest's RTG
                   window is not seeing the DDR core 0 wrote, i.e. the DiagArea ($E96000) arrives as
                   0 and the guest jumps through zero. Read straight from DDR: it is the guest's
                   Fast RAM, identity mapped here. */
                if (g_bus_errors == 1u) {
                    volatile uint32_t *dm = (volatile uint32_t *)(uintptr_t)(Z3660_DIAG_RESERVE_VA + 0x400u);
                    if (berr_readable(a1) && berr_readable(a1 + 0x40000u)) {
                        dm[1] = BE32(*(volatile uint32_t *)(uintptr_t)(a1));
                        dm[2] = BE32(*(volatile uint32_t *)(uintptr_t)(a1 + 0x40000u));
                        dm[3] = BE32(m->A[3].u32);
                        dm[5] = BE32(m->A[6].u32);
                        dm[4] = g_bus_errors;

                        /* The structure exec is walking, around the entry that faulted. The walker
                           in this same dump is `lea (a0, d1*4),a0` / `move.l (a0),d1` with A0 the
                           page table and D1 the entry; the fault address is A0 + D1*4. Dumping the
                           rows either side says whether the bad pointer is the FIRST one there (the
                           damage is older) or a neighbour is still good (the damage is exactly this
                           slot). A0 in the register dump lives in Fast RAM, so it reads here with
                           no handshake. */
                        uint32_t a0 = BE32(m->A[0].u32);
                        if (berr_readable(a0) && berr_readable(a0 + 0x40u)) {
                            for (uint32_t r = 0; r < 8; r++)
                                dm[0x10 + r] = BE32(*(volatile uint32_t *)(uintptr_t)(a0 + r * 16u));
                            dm[0x30] = a0;
                        }

                        asm volatile("dsb" ::: "memory");
                        dm[0] = Z3660_DIAG_MAGIC_BERR;
                    }
                }

                /* Behind Z3660_BERR_DUMP: the structures the guest was walking, and the caller's
                   code. The first fault of a burst is not always the informative one (a walker that
                   failed once keeps failing), so the dump follows every one of the first eight.

                   A5 is where the failing pointer came from: the exec page-table walk does
                   `move.l 0x20(a5),d1` / `andi.w #-512` / `lea (0,a0,d1.l*4)`, so 0x20(a5) IS the mask
                   the block base is built from. If the fault address is $3606xxxx, i.e. a section
                   this core traps (there is no board behind it, so no AllocMem can have returned
                   it), the value in that field is written by someone - and its neighbours say who. */
                if (g_bus_errors <= 8u) {
                    uint32_t a5 = BE32(m->A[5].u32) & ~3u;
                    kprintf("[Z3660] A5=%08x field@20=%08x\n", (unsigned)a5,
                            (unsigned)(berr_readable((a5 + 0x20u) & ~3u)
                                       ? BE32(*(volatile uint32_t *)(uintptr_t)((a5 + 0x20u) & ~3u))
                                       : 0xFFFFFFFFu));
                    for (uint32_t o = 0; o < 0x28u; o += 0x10u)
                        berr_row(a5, o);
                    berr_row(a5, 0x70u);

                    /* The instruction that built it: `from` is the unit that ran BEFORE this one,
                       i.e. the code that handed the bad pointer over. */
                    {
                        uint32_t f = g_dispatch_prev & ~1u;
                        for (uint32_t o = 0; o < 0x18u; o += 0x10u)
                            berr_row(f, o);
                    }

                    /* Disassembled, not hex. Reading a hex dump as 68k is how a "pointer" turned out
                       to be the words of an instruction; Capstone is already linked in for the JIT
                       debug dumps, and disasm_print_b takes any address and count, so the faulting
                       code can be spelled out instead of decoded by hand afterwards. Only the first
                       two faults: each line is a UART round trip. */
                    if (g_bus_errors <= 2u) {
                        extern void disasm_init(void), disasm_open_b(void);
                        extern void disasm_print_b(uint16_t *m68k_addr, uint16_t m68k_count,
                                                   uint32_t *arm_addr, size_t arm_size, uint32_t *arm_start);
                        extern uint32_t g_disasm_ok;

                        disasm_init();
                        disasm_open_b();
                        if (g_disasm_ok) {
                            uint32_t start = (pc & ~1u) - 8u;      /* a little context before it */
                            if (berr_readable(start)) {
                                kprintf("[Z3660] disasm at the faulting PC:\n");
                                disasm_print_b((uint16_t *)(uintptr_t)start, 10, 0, 0, 0);
                                kprintf("\n");
                            }
                            /* ...and the caller, which is where the bad pointer is built. */
                            start = g_dispatch_prev & ~1u;
                            if (berr_readable(start)) {
                                kprintf("[Z3660] disasm at the caller (%08x):\n", (unsigned)start);
                                disasm_print_b((uint16_t *)(uintptr_t)start, 8, 0, 0, 0);
                                kprintf("\n");
                            }
                        }
                    }
                }
            }
        }
    }
}

/* Bring-up probe: a snapshot of the transport, in the OCM, so core0 can see what the bus did with
   the cycle. t[0] = tag | cmd, t[1] = address, t[2] = REG5 (0 running, 0x80000000 posted and still
   in flight, 1 done, 2 bus error), t[3] = counters (bus errors << 16 | timeouts), t[4] = REG4.
   Writes are posted: their ack is only retired by the next read, so this snapshot is the only way
   to know whether the colour write actually completed. */
static inline void bus_probe(uint32_t tag, uint32_t address)
{
    /* A bring-up hook: it snapshots the FPGA's ack register and the counters for an external
       reader. Z3660_emu has no such thing, and it is not free - two extra device reads of the
       FPGA plus a dsb() that drains the write buffer, on EVERY guest access. Armed only while the
       trace is on, so the hot path is what the emulator that works runs. */
    extern volatile uint32_t g_trace_armed;
    if (!g_trace_armed)
        return;
    {
        volatile uint32_t *t = (volatile uint32_t *)(uintptr_t)0xC00FE018u;

        t[0] = tag;
        t[1] = address;
        t[2] = read_reg(REG5);
        t[3] = (g_bus_errors << 16) | (g_timeouts & 0xFFFFu);
        t[4] = read_reg(REG4);
        asm volatile("dsb" ::: "memory");
    }
}

/* Every access the guest makes to the real Amiga goes through these two (the data abort handler
   ends up here). They are the last thing between the emulated m68k and real hardware, so when the
   guest dies inside a handler, the last line this prints IS the access that never came back.
   The cap is high on purpose: with the guest stuck in a loop, what it is retrying is the whole
   point of the trace. Lower it by hand if the log gets too long. */
static uint32_t g_bus_trace = 0;
static uint32_t g_bus_trace_max = 0;  /* off until z3660_trace_arm() says the moment has come: the
                                         early boot alone (colour ramp, CIA polling) eats any cap
                                         spent from the start, and that is the noise that buried
                                         the autoconfig trace. */

/* The last byte read from CIA-A's port A ($BFE001). The Kickstart's early boot spends its time
   polling that register waiting for a bit to change (the CIA's VBLANK flag), so when it gets stuck
   the question is whether that byte ever changes at all. */
volatile uint32_t g_last_cia_a = 0xFFFFFFFFu;

/* The interrupt-related registers are the ones that matter when the guest sits in a wait loop with
   IPLs coming in: they are what the handler touches to acknowledge and re-arm. Printed always (up
   to a much higher cap) so the sequence the VBLANK handler performs is visible even when the
   general bus trace has already run out. */
static uint32_t g_irq_trace = 0;
static uint32_t g_irq_trace_max = 0;  /* same: armed on demand, see z3660_trace_arm() */

static int bus_trace_is_irq_reg(uint32_t a)
{
    return (a >= 0x00dff000u && a < 0x00e00000u)     /* custom chips: INTENA/INTREQ/DMACON... */
        || (a >= 0x00bfe000u && a < 0x00c00000u);    /* the two CIAs                             */
}

static void bus_trace(uint32_t address, const char **pfx)
{
    if (bus_trace_is_irq_reg(address)) {
        if (g_irq_trace >= g_irq_trace_max) { *pfx = 0; return; }
        g_irq_trace++;
        *pfx = "[Z3660:IRQ]";
        return;
    }
    if (g_bus_trace >= g_bus_trace_max) { *pfx = 0; return; }
    g_bus_trace++;
    *pfx = "[Z3660:BUS]";
}

static void z3660_timer_start(void);   /* defined below, next to the interrupt handler */
void z3660_timer_start_early(void);   /* same thing, callable from the boot path */

/* Start tracing the bus from NOW. The log has to stay readable - the early boot alone is hundreds
   of colour-ramp and CIA accesses, and that noise is what buried the autoconfig trace - so the
   trace is not spent from the first cycle but armed when the moment worth watching arrives: the
   guest's next accesses after a board is configured, say. From there, the last line printed is the
   access that never came back, which is the one thing a silent hang cannot tell you. */
void z3660_trace_arm(const char *why, uint32_t n)
{
    extern volatile uint32_t g_trace_armed;      /* start_z3660.c: the loop's watchdog */
    g_bus_trace = 0; g_bus_trace_max = n;
    g_irq_trace = 0; g_irq_trace_max = n;
    g_trace_armed = 1;
    z3660_timer_start();                         /* the only witness that needs no Amiga lines */
    kprintf("[Z3660:TRACE] tracing the bus from here - %u accesses of each kind - after %s\n",
            (unsigned)n, why);
}

/* Called from every bus cycle of the guest: the last place that can be watched before the park.
   A healthy stack costs one load and one compare; the moment the guard word is gone or SP is not
   inside arm_stack, it prints WHERE (the caller) and stops printing after a few lines. */
static void z3660_stack_check_bus(const char *why)
{
    static uint32_t hits = 0;
    if (hits >= 4u)
        return;
    extern uint32_t *z3660_stack_guard(void);          /* start_z3660.c */
    uint32_t *g = z3660_stack_guard();
    uint32_t sp_now;
    asm volatile("mov %0, sp" : "=r"(sp_now));
    if (!g)
        return;
    int below = (sp_now < (uint32_t)(uintptr_t)(g + 1));
    int smashed = (*g != 0x5A5AA5A5u);
    if (below || smashed) {
        hits++;
        kprintf("[Z3660:STACK] %s: sp=%08x low=%08x guard=%08x - %s%s (caller %p)\n",
                why, (unsigned)sp_now, (unsigned)(uintptr_t)g, (unsigned)*g,
                below ? "SP BELOW STACK" : "", smashed ? " GUARD SMASHED" : "",
                __builtin_return_address(0));
    }
}

/* DIAG (temporary): SysInfo reports 130 MB of CPU RAM, that is 128 MB plus a 2 MB block at
   $10000000 - chip RAM's own size - merged because it is adjacent. undecoded() already answers all
   ones there, so the block is not being probed through the bus: log the first accesses anyway, and
   their size, so the caller can be named. */
static int g_gap_log = 0;
static void z3660_gap_log(uint32_t a, int wr, uint32_t v)
{
    if (a < 0x10000000u || a >= 0x10200000u)
        return;
    if (g_gap_log >= 16)
        return;
    g_gap_log++;
    kprintf("[Z3660:GAP] %s %08x %08x (from %p)\n", wr ? "wr" : "rd", a, v,
            __builtin_return_address(0));
}

static void arm_write_amiga(uint32_t address, uint32_t data, uint32_t cmd)
{
    z3660_stack_check_bus("wr");
    const char *pfx;
    /* Empty space: the cycle is dropped here instead of paying the handshake. Same answer as the
       emulator's dummy_write (it does nothing), and the same for the read side below. */
    if (undecoded(address)) {
        z3660_gap_log(address, 1, data);
        return;
    }
    bus_trace(address, &pfx);
    if (pfx)
        kprintf("%s wr %08x = %08x cmd %02x  (from %p)\n", pfx, address, data, cmd,
                __builtin_return_address(0));
    wait_pipe_empty();
    write_reg(REG2, address);
    write_reg(REG3, data);
    g_last_write_address = address;
    NOP;
    write_reg(REG4, CMD_BASE | cmd);   /* posted: the ack is retired by the next read */
    bus_probe(0xB00B0000u | (cmd & 0xFFu), address);
}

static uint32_t arm_read_amiga(uint32_t address, uint32_t cmd, int size)
{
    z3660_stack_check_bus("rd");
    const char *pfx;
    /* Empty space: 0xFFFFFFFF without a bus cycle, what the emulator's dummy_read returns. */
    if (undecoded(address)) {
        z3660_gap_log(address, 0, (uint32_t)size);
        /* Same rule as the abort handler's open-bus branch: the dead Z3 gap answers the
           complement of the address, never all ones. */
        if (address >= 0x10000000u && address < 0x40000000u)
            return ~(uint32_t)address;
        return 0xFFFFFFFFu;
    }
    bus_trace(address, &pfx);
    if (pfx)
        kprintf("%s rd %08x cmd %02x  (from %p)\n", pfx, address, cmd,
                __builtin_return_address(0));
    wait_pipe_empty();
    write_reg(REG2, address);
    wait_write_ack();
    NOP;
    write_reg(REG4, CMD_BASE | cmd);
    wait_read_ack(address, size);
    check_bus_error(read_reg(REG5), address);
    bus_probe(0xB00A0000u | (cmd & 0xFFu), address);
    {
        uint32_t v = read_reg(REG7);
        if ((address & 0x00FFFFFFu) == 0x00bfe001u)
            g_last_cia_a = v;
        return v;
    }
}

void arm_write_amiga_long(uint32_t address, uint32_t data) { arm_write_amiga(address, data, WRITE_ | LONG_); }
void arm_write_amiga_word(uint32_t address, uint32_t data) { arm_write_amiga(address, data, WRITE_ | WORD_); }
void arm_write_amiga_byte(uint32_t address, uint32_t data) { arm_write_amiga(address, data, WRITE_ | BYTE_); }

uint32_t arm_read_amiga_long(uint32_t address) { return arm_read_amiga(address, READ_ | LONG_, 2); }
uint32_t arm_read_amiga_word(uint32_t address) { return arm_read_amiga(address, READ_ | WORD_, 1); }
uint32_t arm_read_amiga_byte(uint32_t address) { return arm_read_amiga(address, READ_ | BYTE_, 0); }

/* ---- The machine's own address space (autoconfig, board windows, overlay): boards_z3660.c.
   Consulted before the bus, exactly as cpu_emulator.cpp's read/write memory handlers do. ---- */
int z3660_board_read_8(uint32_t a, uint32_t *v);
int z3660_board_read_16(uint32_t a, uint32_t *v);
int z3660_board_read_32(uint32_t a, uint32_t *v);
int z3660_board_write_8(uint32_t a, uint32_t value);
int z3660_board_write_16(uint32_t a, uint32_t value);
int z3660_board_write_32(uint32_t a, uint32_t value);
void z3660_board_ovl_write(uint32_t address, uint32_t value);
void z3660_boards_init(void);

/* ---- The ps_* contract (src/pistorm/ps_protocol.h) ------------------------------------------
   The lane arithmetic below is the emulator's, unchanged: arm_read_amiga_byte/word return the
   aligned 32-bit word of the m68k's big-endian layout in the register, and (address & 3) selects
   which lane the byte or the word being asked for sits in. See the note at the top of the file. */

static unsigned int ps_read_8_raw(unsigned int);
static unsigned int ps_read_16_raw(unsigned int);
static unsigned int ps_read_32_raw(unsigned int);
static void ps_write_8_raw(unsigned int, unsigned int);
static void ps_write_16_raw(unsigned int, unsigned int);
static void ps_write_32_raw(unsigned int, unsigned int);
static void z3660_brd_log(uint32_t a, int wr, uint32_t v, int size);

/* DIAG (temporary): the Kickstart sizes the fast RAM before exec builds the node, and it never
   touches the dead $10000000 gap (no bus access at all), so the size has to come from a register
   it reads here: Gary/Ramsey/Buster live at $D00000-$DFFFFF on the A4000. Log the first reads and
   writes of that area, with their values, so the source of "130 MB" can be named. */
static int g_brd_log = 0;
static void z3660_brd_log(uint32_t a, int wr, uint32_t v, int size)
{
    if (a < 0x00D00000u || a >= 0x00E00000u)
        return;
    if (g_brd_log >= 32)
        return;
    g_brd_log++;
    kprintf("[Z3660:BRD] %s%d %06x = %08x\n", wr ? "wr" : "rd", size, a, v);
}

void ps_write_8(unsigned int address, unsigned int value)
{
    z3660_brd_log(address, 1, (uint32_t)value, 8);
    ps_write_8_raw(address, value);
}

static void ps_write_8_raw(unsigned int address, unsigned int value)
{
    z3660_board_ovl_write(address, value);

    if (z3660_board_write_8(address, value))
        return;

    switch (address & 3) {
        case 0:  arm_write_amiga_byte(address, value << 24); break;
        case 1:  arm_write_amiga_byte(address, value << 16); break;
        case 2:  arm_write_amiga_byte(address, value <<  8); break;
        case 3:
        default: arm_write_amiga_byte(address, value);       break;
    }
}

void ps_write_16(unsigned int address, unsigned int value)
{
    z3660_brd_log(address, 1, (uint32_t)value, 16);
    ps_write_16_raw(address, value);
}

static void ps_write_16_raw(unsigned int address, unsigned int value)
{
    if (z3660_board_write_16(address, value))
        return;

    switch (address & 3) {
        case 0:
            arm_write_amiga_word(address, value << 16);
            break;
        case 1:
            arm_write_amiga_byte(address,     value <<  8);
            arm_write_amiga_byte(address + 1, value <<  8);
            break;
        case 2:
            arm_write_amiga_word(address, value);
            break;
        case 3:
        default:
            arm_write_amiga_byte(address,     value >>  8);
            arm_write_amiga_byte(address + 1, value << 24);
            break;
    }
}

void ps_write_32(unsigned int address, unsigned int value)
{
    z3660_brd_log(address, 1, (uint32_t)value, 32);
    ps_write_32_raw(address, value);
}

static void ps_write_32_raw(unsigned int address, unsigned int value)
{
    if (z3660_board_write_32(address, value))
        return;

    switch (address & 3) {
        case 0:
            arm_write_amiga_long(address, value);
            break;
        case 1:
            arm_write_amiga_byte(address,     value >>  8);
            arm_write_amiga_word(address + 1, value >>  8);
            arm_write_amiga_byte(address + 3, value << 24);
            break;
        case 2:
            arm_write_amiga_word(address,     value >> 16);
            arm_write_amiga_word(address + 2, value << 16);
            break;
        case 3:
        default:
            arm_write_amiga_byte(address,     value >> 24);
            arm_write_amiga_word(address + 1, value <<  8);
            arm_write_amiga_byte(address + 3, value <<  8);
            break;
    }
}

unsigned int ps_read_8(unsigned int address)
{
    unsigned int r = ps_read_8_raw(address);
    z3660_brd_log(address, 0, (uint32_t)r, 8);
    return r;
}

static unsigned int ps_read_8_raw(unsigned int address)
{
    uint32_t v;

    if (z3660_board_read_8(address, &v))
        return v;

    switch (address & 3) {
        case 0:  return (arm_read_amiga_byte(address) >> 24) & 0xFF;
        case 1:  return (arm_read_amiga_byte(address) >> 16) & 0xFF;
        case 2:  return (arm_read_amiga_byte(address) >>  8) & 0xFF;
        case 3:
        default: return (arm_read_amiga_byte(address)      ) & 0xFF;
    }
}

unsigned int ps_read_16(unsigned int address)
{
    unsigned int r = ps_read_16_raw(address);
    z3660_brd_log(address, 0, (uint32_t)r, 16);
    return r;
}

static unsigned int ps_read_16_raw(unsigned int address)
{
    uint32_t v;

    if (z3660_board_read_16(address, &v))
        return v;

    switch (address & 3) {
        case 0:
            return (arm_read_amiga_word(address) >> 16) & 0xFFFF;
        case 1:
            return ((arm_read_amiga_byte(address    ) >> 8) & 0xFF00)
                 | ((arm_read_amiga_byte(address + 1) >> 8) & 0x00FF);
        case 2:
            return (arm_read_amiga_word(address)) & 0xFFFF;
        case 3:
        default:
            return ((arm_read_amiga_byte(address    ) << 8) & 0xFF00)
                 | ((arm_read_amiga_byte(address + 1) >> 24) & 0x00FF);
    }
}

unsigned int ps_read_32(unsigned int address)
{
    unsigned int r = ps_read_32_raw(address);
    z3660_brd_log(address, 0, (uint32_t)r, 32);
    return r;
}

static unsigned int ps_read_32_raw(unsigned int address)
{
    uint32_t v;

    if (z3660_board_read_32(address, &v))
        return v;

    switch (address & 3) {
        case 0:
            return arm_read_amiga_long(address);
        case 1:
            return ((arm_read_amiga_byte(address    ) << 8) & 0xFF000000)
                 | ((arm_read_amiga_word(address + 1) << 8) & 0x00FFFF00)
                 | ((arm_read_amiga_byte(address + 3) >> 24) & 0x000000FF);
        case 2:
            return ((arm_read_amiga_word(address    ) << 16) & 0xFFFF0000)
                 | ((arm_read_amiga_word(address + 2) >> 16) & 0x0000FFFF);
        case 3:
        default:
            return ((arm_read_amiga_byte(address    ) << 24) & 0xFF000000)
                 | ((arm_read_amiga_word(address + 1) >> 8) & 0x00FFFF00)
                 | ((arm_read_amiga_byte(address + 3) >> 8) & 0x000000FF);
    }
}

/* ---- IPL and reset lines ------------------------------------------------------------------- */

/* ---- PS GPIO: the lines the CPLD drives (Z3660_emu/src/main.cpp, ipl_main_read) ---- */
#define GPIO_DATA_RO     0x60u                        /* bank 0 (MIO 0..31), read-only */
#define GPIO_DIRM_0      0x204u                       /* bank 0 direction (1 = output) */
#define GPIO_OEN_0       0x208u                       /* bank 0 output enable          */
#define GPIO_INT_STS_0   0x218u                       /* bank 0 irq status (W1C)       */
#define GPIO_INT_TYPE_0  0x21Cu                       /* 0 = level, 1 = edge           */
#define GPIO_INT_POL_0   0x220u                       /* 0 = low/falling, 1 = high/rising */
#define GPIO_INT_ANY_0   0x224u                       /* 1 = both edges (with TYPE=1)  */
#define GPIO_INT_EN_0    0x210u                       /* bank 0 irq enable             */
#define MIO_IPL0         0                            /* IPL bit 0                    */
#define MIO_IPL1         9                            /* IPL bit 1                    */
#define MIO_IPL2         12                           /* IPL bit 2                    */
#define MIO_n040RSTI     10                           /* A4000 reset line, active low */
#define MIO_NBG_ARM      15                           /* bus *not* granted (input)    */
#define IPL_PINS_MASK    ((1u << MIO_IPL0) | (1u << MIO_IPL1) | (1u << MIO_IPL2))

static inline uint32_t z3660_gpio(void)
{
    uint32_t r = rd32le(ZYNQ_GPIO_BASE + GPIO_DATA_RO);

    /* Is the GPIO answering at all, and what does it say? The first reads are printed: if this
       peripheral ever stops answering, the emulator dies inside the interrupt-delivery path with
       no other clue. */
    {
        static uint32_t n = 0;
        if (Z3660_HW_TRACE && n < 8) {
            n++;
            kprintf("[Z3660:GPIO] DATA_RO=%08x IPL=%u%u%u reset=%u nbg=%u\n",
                    r,
                    (unsigned)((r >> MIO_IPL2) & 1u), (unsigned)((r >> MIO_IPL1) & 1u),
                    (unsigned)((r >> MIO_IPL0) & 1u), (unsigned)((r >> MIO_n040RSTI) & 1u),
                    (unsigned)((r >> MIO_NBG_ARM) & 1u));
        }
    }
    return r;
}

/* Configured on first use: read_ipl() runs long before anything else would call it. */
static void z3660_ipl_irq_config(void);

/* What the GPIO block makes of the Amiga's IPL lines, for the loop's witness: the raw status
   register (bits that latched), the enabled bits, and whether anything was ever taken. Two
   different failures look identical from the outside - "the lines never produced an edge" and
   "the edge is there and the GIC does not deliver it" - and this is what tells them apart. */
uint32_t z3660_gpio_status(void)
{
    return rd32le(ZYNQ_GPIO_BASE + GPIO_INT_STS_0);
}

static volatile int g_chipset_in_reset = 1;

/* How many times the GPIO interrupt has actually been taken (the handler only flags them, exactly
   like Z3660_emu's ipl_interrupt_handler). Published to core0 by read_ipl()'s probe. */
static volatile uint32_t g_ipl_irqs = 0;
static volatile uint32_t g_reset_irqs = 0;

/* For the dispatcher's interrupt accounting: one edge of the IPL lines = one entry here. */
uint32_t z3660_ipl_edges(void) { return g_ipl_irqs; }

/* IPL as the m68k sees it: 0..7, active low on the pins, 7 = "no interrupt". The A4000 holds IPL
   at 7 while its reset line is asserted, so no level is reported then.

   READ IT TWICE, LIKE Z3660_emu DOES. The real IPL lines glitch, and a single sample reports
   false levels - which the guest then acts on (or worse, never sees the VBlank it is waiting
   for).

   BUT KEEP IT CHEAP: this is called from the emulator's inner loop, on every iteration. Two
   samples and take what there is - exactly the cost Z3660_emu pays. (Its read_irq2 comes from
   the same read1 it already had, so it does not even re-read the pin; an unbounded re-read loop
   here would make every poll cost tens of GPIO reads and slow the whole emulator to a crawl.) */
static int read_ipl(void)
{
    (void)z3660_gpio();             /* the first sample is deliberately not used: what matters is
                                       that the poll costs TWO reads and not a re-read loop (the
                                       measured double-sample of the emulator), so keep the call
                                       and drop the value */
    uint32_t r2 = z3660_gpio();

    z3660_ipl_irq_config();          /* edge sensing on MIO 0/9/12 + reset, once */

    g_chipset_in_reset = (((r2 >> MIO_n040RSTI) & 1u) == 0u);

    if (g_chipset_in_reset)
        return 0;

    /* Probe for core0: IPL level in bits 7..0 and, in bits 31..16, how many times it changed.
       Without a console this is the only way to see whether the Amiga is actually raising
       interrupts at video rate or sitting at 7 forever.
       A second word right after holds the interrupts actually *taken* (IPL << 16 | reset): the
       difference between "the level changes" and "the GIC delivers it to core1" is exactly where
       the remaining risk is. */
    {
        /* The probe is DIAGNOSTICS, and it was costing real bandwidth: with the poll block running
           millions of times a second (measured: 2.7M polls/s), these two OCM writes were ~10 million
           AXI writes per second on the same interconnect that serves the chip RAM bridge - for a
           slot nobody reads (core0 does not touch CORE1_SCRATCH). Kept behind the trace switch that
           already exists, and the counters keep counting so the value is right the moment it arms. */
        extern volatile uint32_t g_trace_armed;
        static uint32_t last_ipl = 0xFFFFFFFFu, changes = 0, seen = 0;
        uint32_t ipl = ((((r2 >> MIO_IPL0) & 1u)      )
                      | (((r2 >> MIO_IPL1) & 1u) << 1)
                      | (((r2 >> MIO_IPL2) & 1u) << 2));
        if (last_ipl != 0xFFFFFFFFu && ipl != last_ipl)
            changes++;
        last_ipl  = ipl;
        if (g_trace_armed) {
            seen++;
            wr32le(CORE1_SCRATCH_VA + 0x002Cu, (changes << 16) | (ipl << 8) | (seen & 0xFFu));
            wr32le(CORE1_SCRATCH_VA + 0x0030u, (g_ipl_irqs << 16) | (g_reset_irqs & 0xFFFFu));
        }
    }

    return (int)((((r2 >> MIO_IPL0) & 1u)      )
               | (((r2 >> MIO_IPL1) & 1u) << 1)
               | (((r2 >> MIO_IPL2) & 1u) << 2));
}

/* ---------------------------------------------------------------------------------------------
   The Amiga's IPL and its reset reach core1 as ONE GPIO interrupt.

   This is Z3660_emu's scheme (main.cpp: InterruptSystemInit / ipl_interrupt_handler), which is the
   one that works on this board:
     - the CPLD drives MIO 0/9/12 (IPL) and n040RSTI (reset) as edge-sensed inputs;
     - the PS GPIO turns any of those edges into an interrupt (GPIO id 52, a shared peripheral
       interrupt);
     - the GIC routes it to core1 - core0 does not read the IPLs, so it must not get it;
     - the handler only *flags* it (Z3660_emu increments ipl_read and nothing else): the actual
       re-read of the pins happens later, in read_ipl(), with the two-sample filter.

   The reset is a source too (EDGE_FALLING in Z3660_emu, the line is active low): a hot reset would
   otherwise be seen only by the next poll, and the guest's reset has to be noticed at once.
   --------------------------------------------------------------------------------------------- */
#define ZYNQ_GIC_DIST_BASE 0xF8F01000u                  /* distributor (shared with core0!)     */
#define ZYNQ_GIC_CPU_BASE  0xF8F00100u                  /* CPU interface (per core)             */
#define GIC_ICDISER        0x100u                       /* +4*(id/32), bit id%32: enable        */
#define GIC_ICDISPENDR     0x200u                       /* +4*(id/32), bit id%32: pending       */
#define GIC_ICDICFR        0xC00u                       /* +4*(id/16), 2 bits per id: 0=level   */
#define GIC_ICDIPRIORITYR  0x400u                       /* +4*(id&~3): 1 byte per id            */
#define GIC_ICDITARGETSR   0x800u                       /* +4*(id&~3): 1 byte per id, bit0=cpu0 */
#define GIC_ICCICR         0x00u
#define GIC_ICCPMR         0x04u
#define GIC_ICCIAR         0x0Cu
#define GIC_ICCEOIR        0x10u
#define GPIO_IRQ_ID        52u                          /* XPAR_XGPIOPS_0_INTR, the PS GPIO     */

/* The IRQ handler. The vector table sends 0x18 here (see armhf/vectors.c). The attribute makes
   the compiler emit the exception prologue/epilogue: we cannot return to IRQ mode by hand. */
/* ---- The A9's private timer: a heartbeat that does not depend on the Amiga --------------------
   When the guest goes quiet and the emulator loop never comes back, the GPIO interrupt is no
   witness at all: with the guest's interrupt mask closed the Amiga raises no IPL, so nothing
   arrives and the handler is never entered. The Cortex-A9's private timer (PPI 29, per core) is the
   one interrupt that fires whatever the machine is doing, so it is what reports the two things
   nothing else can: that the ARM is still executing at all, and the last PC the guest was seen at
   - which names the routine it went away in. Started only when the traces are armed. */
#define ZYNQ_SCU_TIMER_BASE 0xF8F00600u
#define SCU_TIMER_LOAD      0x00u
#define SCU_TIMER_CONTROL   0x08u
#define SCU_TIMER_ISR       0x0Cu
#define SCU_TIMER_IRQ_ID    29u

/* What the GIC makes of one interrupt, read back from the silicon: pending, enabled, target,
   priority, and this core's interface. Those five numbers say exactly which link drops an
   interrupt that the source has already latched - it is the difference between "the GPIO is not
   presenting it" (pending clear) and "it is pending and this core does not take it" (pending set,
   target/priority/interface wrong). */
void z3660_gic_state(uint32_t id, uint32_t *o)
{
    o[0] = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDISPENDR + 4u * (id / 32u));
    o[1] = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDISER    + 4u * (id / 32u));
    o[2] = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDITARGETSR + (id & ~3u));
    o[3] = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDIPRIORITYR + (id & ~3u));
    o[4] = rd32le(ZYNQ_GIC_CPU_BASE + GIC_ICCPMR);
    o[5] = rd32le(ZYNQ_GIC_CPU_BASE + GIC_ICCICR);
    o[6] = (rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDICFR + 4u * (2u + (id - 32u) / 16u))
            >> (2u * ((id - 32u) % 16u))) & 3u;
}

/* Started from the boot path (z3660_boards_init's caller) so the heartbeat covers the whole run and
   not just the part after the RTG board is configured. */
void z3660_timer_start_early(void)
{
    z3660_timer_start();
}

/* The A9 heartbeat. Kept as a switch because it is an INTERRUPT that fires in the middle of
   whatever the guest and the transport are doing - and its handler prints, which is a UART/FIFO
   write over AXI. Two runs that differ only in this (prueba/rtg-sola, no heartbeat: the guest
   reaches $FB6E12; this branch, 50 ms heartbeat: it stops at the $F80F2E scan) make it the first
   suspect for the difference. Set to 1 to get the liveness witness back. */
#define Z3660_HEARTBEAT 0

static void z3660_timer_start(void)
{
    if (!Z3660_HEARTBEAT)
        return;

    uint32_t off = SCU_TIMER_IRQ_ID & ~3u;
    uint32_t sh  = 8u * (SCU_TIMER_IRQ_ID & 3u);
    uint32_t prio;

    /* CPUCLK/2 counts at 333.5 MHz on this board, so 16666666 is ~50 ms. Fifty, not five hundred:
       the guest dies somewhere in the first couple of seconds after the RTG board is configured, and
       the first half-second tick used to arrive after it was already gone (the whole log of the run
       that finally booted the published alfa carried not one heartbeat). At 50 ms the last line
       before the silence dates the death to within a twentieth of a second. */
    wr32le(ZYNQ_SCU_TIMER_BASE + SCU_TIMER_LOAD, 16666666u);
    wr32le(ZYNQ_SCU_TIMER_BASE + SCU_TIMER_ISR, 1u);
    wr32le(ZYNQ_SCU_TIMER_BASE + SCU_TIMER_CONTROL, 7u);        /* enable, auto-reload, irq on */

    prio = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDIPRIORITYR + off);
    prio &= ~(0xFFu << sh);
    prio |=  (0xA0u << sh);
    wr32le(ZYNQ_GIC_DIST_BASE + GIC_ICDIPRIORITYR + off, prio);
    wr32le(ZYNQ_GIC_DIST_BASE + GIC_ICDISER + (4u * (SCU_TIMER_IRQ_ID / 32u)),
           1u << (SCU_TIMER_IRQ_ID % 32u));
}

__attribute__((interrupt("IRQ"))) void z3660_arm_irq(void)
{
    uint32_t iar = rd32le(ZYNQ_GIC_CPU_BASE + GIC_ICCIAR);
    uint32_t id  = iar & 0x3FFu;

    if (id == SCU_TIMER_IRQ_ID) {
        extern volatile uint32_t g_guest_pc_live;
        static uint32_t t_prints = 0, last_pc = 0, same_pc = 0;

        wr32le(ZYNQ_SCU_TIMER_BASE + SCU_TIMER_ISR, 1u);
        /* The abort path's breadcrumb print stays off: it is armed by hand (g_trap_trace = 1) when a
           silent death has to be chased, not on every boot. */
        /* How long the guest has been sitting on the same PC. Half a second per tick, so a dozen
           lines say "it has not moved in six seconds" - which is what separates a long memory fill
           (the Kickstart's own code at the PC, running flat out) from a guest that is truly stuck.
           A fill loop is a CLOSED inner loop: the emulator loop cannot pass while it runs, so the
           PC is the only thing that says whether it is progressing. */
        if (g_guest_pc_live == last_pc) {
            same_pc++;
        } else {
            last_pc = g_guest_pc_live;
            same_pc = 0;
        }
        /* One line a second, for ever - the log must never go quiet on its own. A capped heartbeat is
           worse than none: it reads as a dead machine when the guest is merely slow, and that
           misreading is exactly what cost this session an evening (forty lines ran out mid-boot and
           the last line in the log was taken for the end of the run). No milliseconds either: the
           number that used to be printed there was a hardcoded 500 and did not describe the tick at
           all. */
        t_prints++;
        if (t_prints == 1u || (t_prints % 20u) == 0u) {
            kprintf("[Z3660:ISR] timer: ARM alive; guestPC=%08x %s for %u ticks; ipl_irqs=%u\n",
                    (unsigned)g_guest_pc_live, same_pc ? "UNCHANGED" : "moved",
                    (unsigned)same_pc, (unsigned)g_ipl_irqs);
            /* The autoconfig state, every fourth tick - and immediately, marked, the moment a canary
               breaks. Those globals were caught holding addresses instead of bitmaps, which means
               something is writing into the port's own data; this says when it starts. */
            {
                extern void z3660_autoc_state(uint32_t *o);
                uint32_t st[8];
                int bad;

                z3660_autoc_state(st);
                bad = (st[6] != 0xC0FFEE01u || st[7] != 0xC0FFEE02u);
                {
                    kprintf("[Z3660:ISR]   autoconfig state: cfg=%x/%x shut=%x/%x en=%x/%x canary=%x/%x%s\n",
                            (unsigned)st[0], (unsigned)st[1], (unsigned)st[2], (unsigned)st[3],
                            (unsigned)st[4], (unsigned)st[5], (unsigned)st[6], (unsigned)st[7],
                            bad ? "  *** CANARY BROKEN ***" : "");
                }
            }
        }
    } else if (id == GPIO_IRQ_ID) {
        uint32_t sts = rd32le(ZYNQ_GPIO_BASE + GPIO_INT_STS_0);

        /* CLEAR THE LATCHED BITS (W1C), exactly as Z3660_emu's ipl_interrupt_handler does with
           `INTSTS &= 0x1201`. This is not tidiness, it is the whole thing: the GPIO latches the
           edge, raises ONE pulse towards the GIC and does not pulse again while the bit stays set.
           With the bits never cleared, the very first edge of the IPL lines (which happens long
           before the GIC is armed for this core) burned that one pulse, and no interrupt was ever
           delivered afterwards - which is exactly the ipl_irqs=0 seen in every single run, with
           gpio=d6ffe810 showing MIO 9 and MIO 12 latched but nothing ever taken. Clear after
           reading and before deciding, so the count is still made from what was latched. */
        wr32le(ZYNQ_GPIO_BASE + GPIO_INT_STS_0, sts & (IPL_PINS_MASK | (1u << MIO_n040RSTI)));

        if (sts & IPL_PINS_MASK) {
            /* WAKE THE GUEST'S INTERRUPT PATH. Until now this flag was only a counter: the level
               was re-read from the emulator loop every 32 unit exits, which measured as the audio
               of demos and games sliding behind the picture (one recognition later than a buffer
               boundary repeats a sample buffer and the stream slips). The edge IS the event, so:
               PINT makes the JIT leave a closed loop on the next pass (jit_r10c.c,
               EMIT_LoopBackEdge_r10c) and makes the dispatcher poll without waiting for its
               countdown; the countdown is zeroed as well because the unit chain in
               fast_dispatch_run only tests that one, and 0 - 1 <= 0 there, so the race with its
               own read-modify-write is harmless. */
            extern struct M68KState *__m68k_state;
            extern volatile int ipl_poll_countdown;
            g_ipl_irqs++;

            /* ---- the periodic D-cache sweep Z3660_emu does in isr_video() -------------------
               Its VBLANK handler calls Xil_L1DCacheFlush() on every frame (main.cpp:781), and
               that is not a detail: with the JIT at full speed the guest writes guest RAM far
               faster than the per-command flushes drain, so core0 keeps reading stale buffers
               even when every command list is right. It costs a few hundred cycles per edge and
               it is what makes the machine independent of how fast the guest happens to run.
               Without it, booting with the fast JIT stalls in Kickstart; with it, the slow-JIT
               cache thrashing that used to mask the problem is no longer needed. */
            {
                extern void z3660_guest_cache_flush(void);
                extern volatile uint32_t g_guest_dcache_clean;
                if (g_guest_dcache_clean)
                    z3660_guest_cache_flush();
            }

            if (__m68k_state)
                __m68k_state->PINT = 1;
            ipl_poll_countdown = 0;
        }
        if (sts & (1u << MIO_n040RSTI))
            g_reset_irqs++;

        /* Armed-only liveness. This is the only code that runs while the JIT is spinning, so it is
           the only witness that the machine is still executing at all: from outside, a guest inside
           a JIT-closed inner loop looks exactly like a hang, because the emulator loop never comes
           back to say anything. It also answers whether the Amiga's IPL lines reach the ARM at all
           - which is what the guest waits on whenever it sits in a VBLANK loop, and what a black
           screen with a silent console would look like if they did not. */
        {
            extern volatile uint32_t g_trace_armed, g_guest_pc_live;
            static uint32_t isr_prints = 0;
            if (g_trace_armed && isr_prints < 24u &&
                ((g_ipl_irqs + g_reset_irqs) % 16u) == 0u) {
                isr_prints++;
                kprintf("[Z3660:ISR] alive: ipl_irqs=%u reset_irqs=%u guestPC=%08x pins=%08x\n",
                        (unsigned)g_ipl_irqs, (unsigned)g_reset_irqs,
                        (unsigned)g_guest_pc_live, (unsigned)rd32le(ZYNQ_GPIO_BASE + GPIO_DATA_RO));
            }
        }

        /* W1C: clear exactly what we consumed, nothing else. */
        wr32le(ZYNQ_GPIO_BASE + GPIO_INT_STS_0, sts & (IPL_PINS_MASK | (1u << MIO_n040RSTI)));
    }

    wr32le(ZYNQ_GIC_CPU_BASE + GIC_ICCEOIR, iar);        /* end of interrupt */
}

/* The IPL and the reset are edge-sensed in the FPGA and published on MIO 0/9/12 and 10
   (Z3660_emu sets exactly these, and clears exactly bits 0/9/12 and 10 in INT_STS). Called on the
   first read_ipl(): by then init_vectors() has already installed the vector table and the IRQ
   stack this handler needs. */
static void z3660_ipl_irq_config(void)
{
    static int done = 0;
    uint32_t bits = IPL_PINS_MASK;
    uint32_t prio, target;

    if (done)
        return;
    done = 1;

    /* inputs (reset value is input, but do not rely on it), no output driver */
    wr32le(ZYNQ_GPIO_BASE + GPIO_DIRM_0, rd32le(ZYNQ_GPIO_BASE + GPIO_DIRM_0) & ~bits);
    wr32le(ZYNQ_GPIO_BASE + GPIO_OEN_0,  rd32le(ZYNQ_GPIO_BASE + GPIO_OEN_0)  & ~bits);

    /* interrupt sensing:
         - IPL (MIO 0/9/12): edge sensitive, BOTH edges (Z3660_emu uses EDGE_BOTH)
         - reset (MIO 10):   edge sensitive, FALLING only (active low) -> POLARITY bit clear     */
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_TYPE_0, rd32le(ZYNQ_GPIO_BASE + GPIO_INT_TYPE_0)
                                             | bits | (1u << MIO_n040RSTI));
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_POL_0,  rd32le(ZYNQ_GPIO_BASE + GPIO_INT_POL_0)
                                             | bits);
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_POL_0,  rd32le(ZYNQ_GPIO_BASE + GPIO_INT_POL_0)
                                             & ~(1u << MIO_n040RSTI));
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_ANY_0,  rd32le(ZYNQ_GPIO_BASE + GPIO_INT_ANY_0)
                                             | bits);
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_ANY_0,  rd32le(ZYNQ_GPIO_BASE + GPIO_INT_ANY_0)
                                             & ~(1u << MIO_n040RSTI));
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_STS_0,  bits | (1u << MIO_n040RSTI));  /* W1C: clear stale */

    /* GIC. The distributor is SHARED with core0 (its BSP brought it up), so touch only this one
       interrupt: a write-1-to-set enable, and the priority/target bytes of id 52. The target byte
       is the one Z3660_emu writes by hand at 0xF8F01834: bit 1 = core1, and only core1, because
       core0 does not read the IPLs. */
    prio   = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDIPRIORITYR + (GPIO_IRQ_ID & ~3u));
    prio  &= ~(0xFFu << ((GPIO_IRQ_ID & 3u) * 8u));
    prio  |=  (0xA0u << ((GPIO_IRQ_ID & 3u) * 8u));     /* higher than the mask below: it passes */
    wr32le(ZYNQ_GIC_DIST_BASE + GIC_ICDIPRIORITYR + (GPIO_IRQ_ID & ~3u), prio);

    target  = rd32le(ZYNQ_GIC_DIST_BASE + GIC_ICDITARGETSR + (GPIO_IRQ_ID & ~3u));
    target &= ~(0xFFu << ((GPIO_IRQ_ID & 3u) * 8u));
    target |=  (0x02u << ((GPIO_IRQ_ID & 3u) * 8u));    /* CPU1 only */
    wr32le(ZYNQ_GIC_DIST_BASE + GIC_ICDITARGETSR + (GPIO_IRQ_ID & ~3u), target);

    /* LEVEL, not edge (Z3660_emu gets this from XScuGic_CfgInitialize, which the port does not
       call - it only ever touched priority/target/enable). The GPIO block on this chip presents its
       interrupt as an asserted LEVEL that stays up until INT_STS is written, so "level" is the
       truthful description. With the SPI left as edge, the edge that latched before this core was
       armed is simply not recorded: nothing is pending, nothing is delivered, and INT_STS sits
       there set for ever - which is exactly what every log so far shows. 2 bits per id, 16 ids per
       register: 0b00 = level-sensitive. */
    {
        /* The index is NOT id/16: ICDICFR0 covers the SGIs (0-15) and ICDICFR1 the PPIs (16-31),
           so the SPIs start at register 2. Using id/16 for SPI 52 lands on register 3 and leaves
           the real one untouched - which is what happened, and what `cfr=1` in the witness gave
           away: 0b01 is a reserved encoding, neither level nor edge, and a GIC will not deliver an
           interrupt configured that way (pend stayed 0 with the GPIO's INT_STS latched). */
        uint32_t off   = GIC_ICDICFR + 4u * (2u + (GPIO_IRQ_ID - 32u) / 16u);
        uint32_t shift = 2u * ((GPIO_IRQ_ID - 32u) % 16u);
        uint32_t cfr   = rd32le(ZYNQ_GIC_DIST_BASE + off);

        cfr &= ~(3u << shift);
        wr32le(ZYNQ_GIC_DIST_BASE + off, cfr);
    }

    wr32le(ZYNQ_GIC_DIST_BASE + GIC_ICDISER + (4u * (GPIO_IRQ_ID / 32u)),
           1u << (GPIO_IRQ_ID % 32u));

    /* CPU interface of THIS core */
    wr32le(ZYNQ_GIC_CPU_BASE + GIC_ICCPMR, 0xFFu);      /* let every priority through */
    wr32le(ZYNQ_GIC_CPU_BASE + GIC_ICCICR, 1u);         /* signalling on */

    /* Now let the GPIO assert it, and unmask IRQ in the CPSR (Z3660_emu's Xil_ExceptionEnable).
       INT_EN is WRITE-ONLY (xgpiops_hw.h): a read-modify-write there builds the new value out of
       garbage, and INT_DIS is the register that clears bits, so writing only ours is both correct
       and safe. */
    wr32le(ZYNQ_GPIO_BASE + GPIO_INT_EN_0, bits | (1u << MIO_n040RSTI));
    asm volatile("dsb" ::: "memory");
    asm volatile("cpsie i" ::: "memory");
}

int chipset_pending_ipl(void) { return read_ipl(); }

int chipset_alive(void)       { (void)read_ipl(); return !g_chipset_in_reset; }

int chipset_seam_in_reset(void) { return g_chipset_in_reset; }

/* A level-7 interrupt is acknowledged by reading the cartridge port's int7 address, and that cycle
   has to reach the board like any other. Paula's IPL is level-sensitive: no ack to send for the
   other levels (the guest's handler writes INTREQ itself). */
void chipset_ack_ipl(int level)
{
    if (level != 7)
        return;
    (void)ps_read_16(0x00FFFFFEu);
}

unsigned int ps_get_ipl_zero(void) { return (unsigned)read_ipl() == 0u; }

/* ---- Life cycle ---------------------------------------------------------------------------
   Core0 owns the FPGA side of the boot: it pulses FPGA_RESET, loads the ROMs into DDR (which is
   where this core reads the reset vector from) and only then requests the bus and releases us. So
   there is nothing to pulse from here; what we must know is whether the Amiga is still held in
   reset, and that is what chipset_alive() above answers. */

void ps_enable_arm_bus(void);

void ps_setup_protocol(void)
{
    kprintf("[Z3660] transport: AXI slave @ %08x, IPL on MIO %d/%d/%d, reset on MIO %d, "
            "bus grant monitored on MIO %d\n",
            Z3660_AXI_BASE, MIO_IPL0, MIO_IPL1, MIO_IPL2, MIO_n040RSTI, MIO_NBG_ARM);
    kprintf("[Z3660] timeouts: ack %ld/%ld (retry), pipe/write %ld; read pacing: %u nops\n",
            WAIT_TIMEOUT, WAIT_TIMEOUT2, WAIT_TIMEOUT_PIPE, (unsigned)sh_read(SH_nops_read));

    ps_enable_arm_bus();          /* idempotent; usually already sent right after the boot ack */

    (void)read_ipl();
}

volatile uint32_t g_guest_reset_pulsed = 0;

/* "Enable ARM bus": the one-shot command Z3660_emu sends from its startup, and which the port did
   not. Without it the FPGA never grants core0 the bus, so core0 waits forever in its
   while(READ_NBG_ARM()!=0) right after our boot ack - while we, in turn, wait for it to move on.
   It is called from boot() as soon as the ack is out (and again, idempotently, from
   ps_setup_protocol) because in the last measurement the run died before the transport was set
   up: sending it that late is too late. */
void ps_enable_arm_bus(void)
{
    write_reg(REG4, 1u);
}

void ps_pulse_reset(void)
{
    /* A guest reset is core0's business on this board (it drives FPGA_RESET and the CPLD's ARM
       reset); the runtime only has to notice it and re-read the ROM vector, so all this does is
       raise the flag its polling loop watches. TODO(phase 5): agree the actual strobe with core0. */
    g_guest_reset_pulsed = 1;
}

/* The Z3660's own boards (the Z2 SCSI/floppy, the Z3 RTG and the Z3 RAM) are configured in
   software on the CPU side - the FPGA only drives the autoconfig while a real CPU is in charge -
   and that whole layer, plus the router the ps_* functions consult before the bus, lives in
   src/z3660/boards_z3660.c. */

void ps_housekeeper(void) { }
