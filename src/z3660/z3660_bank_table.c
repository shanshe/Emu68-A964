/* Z3660: the page table the JIT indexes instead of testing an address range.

   The generated code does not compare anything. It indexes this table with the top 16 bits of the
   guest address and calls whatever handler that page names:

       LSR  r1, addr, #16
       LDR  r3, [table, r1, LSL #2]      ; page entry -> a block of handler pointers
       LDR  r3, [r3, #offset]            ; ->get_long / ->put_word / ..., a compile-time offset
       BLX  r3                           ; (addr[, value])

   That is how UAEJIT does it (Z3660_emu/src/uae/jit/compemu_midfunc_arm2.cpp,
   jnf_MEM_READMEMBANK / jnf_MEM_WRITEMEMBANK), and it is why there is no branch, no patched jump
   and no scratch register in the emitted access.

   THE TABLE IS FILLED ONCE, AT BOOT, AND NOTHING ELSE WRITES IT. Two properties carry the design:

     - every one of the 64 K entries names a real handler from the first guest instruction on. A
       zero entry is not "unset", it is a load from address 0: the boot died on the third
       instruction of the extended ROM (`move.w #$7fff,$dff096` at $F00006) because the table was
       still zeroes and the guard indexed entry 0.
     - what a page does is decided HERE, by which handler it names, never by a test inside the
       handler. A handler that has to look at the address to decide whether it is RAM is a range
       check moved into C, and the point of the table is not to need one.

   So there are three blocks and every entry names the right one:

     page_ram    a plain ARM ldr/str; guest RAM is mapped 1:1 in the ARM address space
     page_seam   ps_read_32/ps_write_32, the machine's own chain: chipset, ROM, Zorro, and the
                 default for every page nothing else claims - an address with no board behind it
                 answered as an open bus before the table existed and must keep doing so
     page_regs   the RTG/SCSI register window */

#include <stdint.h>

#include "z3660_bank_table.h"
#include "config.h"

extern int  z3660_board_read_32(uint32_t a, uint32_t *v);
extern int  z3660_board_write_32(uint32_t a, uint32_t v);
extern unsigned int ps_read_32(unsigned int address);
extern void         ps_write_32(unsigned int address, unsigned int data);

/* One page entry: exactly the six pointers the JIT indexes, in UAEJIT's addrbank order. uintptr_t
   rather than uint32_t so the initialisers are address constants a static initialiser accepts. */
typedef struct
{
    uintptr_t get_long;
    uintptr_t get_word;
    uintptr_t get_byte;
    uintptr_t put_long;
    uintptr_t put_word;
    uintptr_t put_byte;
} z3660_page_ops_t;

#define PAGE_OPS_FIELDS 6

_Static_assert(sizeof(z3660_page_ops_t) == PAGE_OPS_FIELDS * sizeof(uintptr_t),
               "the JIT reads this block by a fixed offset; a compiler that pads it breaks the table");

volatile uint32_t g_z3660_seam_calls, g_z3660_seam_last, g_z3660_seam_lastval;
volatile uint32_t g_z3660_ram_calls;

/* ------------------------------------------------------------------- RAM: a plain ARM access --- */
/* Does the bank RUN AT ALL? One counter per handler family. If these stay at zero while the guest
   works, the emitted code is not going through the table no matter what the table contains. */
volatile uint32_t g_z3660_ran_reg_get, g_z3660_ran_reg_put;
volatile uint32_t g_z3660_ran_seam_get, g_z3660_ran_seam_put;
volatile uint32_t g_z3660_ran_ram_get, g_z3660_ran_ram_put;

static uint32_t ram_get_long(uint32_t a) { g_z3660_ran_ram_get++; g_z3660_ram_calls++; return *(volatile uint32_t *)(uintptr_t)a; }
static uint32_t ram_get_word(uint32_t a) { return *(volatile uint16_t *)(uintptr_t)a; }
static uint32_t ram_get_byte(uint32_t a) { return *(volatile uint8_t  *)(uintptr_t)a; }
static void ram_put_long(uint32_t a, uint32_t v) { g_z3660_ran_ram_put++; *(volatile uint32_t *)(uintptr_t)a = v; }
static void ram_put_word(uint32_t a, uint32_t v) { *(volatile uint16_t *)(uintptr_t)a = (uint16_t)v; }
static void ram_put_byte(uint32_t a, uint32_t v) { *(volatile uint8_t  *)(uintptr_t)a = (uint8_t)v; }

/* ---- CENSUS: counters only, no access of its own --------------------------------------------

   The tally has to live in the handlers that ACTUALLY serve the access, not in a separate family
   of "direct access" functions. Reason, measured on the board: routing a trap page to a plain
   `*(volatile uint32_t *)a` puts the faulting `ldr` inside a C function called through `blx`, and
   the data-abort handler cannot resume a guest access from there - the guest died on the first
   register access of the boot and reset in a loop ([Z3660] OVL=0 repeating, never reaching
   [JIT:INT]).

   So the counters are bumped from seam_* and reg_*, which is where the access is served anyway. */
volatile uint32_t g_z3660_census[16];

/* Which register offsets the guest actually hammers. The nibble census above only says which 256 MB
   region was touched, which is useless for Warp3D: it lives entirely in one region and the question
   is WHICH registers cost the frames. This buckets by offset inside the window, in 0x100 steps, so a
   hot register shows up as one bright bucket instead of disappearing into a region total.
   Read-only counters, bumped from the handlers that already serve the access. */
#define Z3660_OFF_BUCKETS 32u
volatile uint32_t g_z3660_off_hits[Z3660_OFF_BUCKETS];
volatile uint32_t g_z3660_off_base;      /* window base the buckets are relative to */


static inline void census_hit(uint32_t a)
{
    g_z3660_census[(a >> 28) & 0x0Fu]++;
    /* Only the first 8 KB of the window: that is where every RTG/SCSI register lives. Cheap enough
       to leave in a hot path (one subtract, one shift, one increment in DDR). */
    uint32_t rel = a - g_z3660_off_base;
    if (rel < 0x2000u)
        g_z3660_off_hits[(rel >> 8) & (Z3660_OFF_BUCKETS - 1u)]++;
}

/* ------------------------------------------- the seam: chipset, ROM, Zorro, and the default ------
   The same functions the data-abort router calls, so a page served here behaves exactly as it did
   while it faulted - it just costs a call instead of an exception. */
static uint32_t seam_get_long(uint32_t a) { g_z3660_ran_seam_get++; census_hit(a); g_z3660_seam_calls++; g_z3660_seam_last = a; return ps_read_32(a); }
static uint32_t seam_get_word(uint32_t a) { census_hit(a); return ps_read_32(a) & 0xFFFFu; }
static uint32_t seam_get_byte(uint32_t a) { census_hit(a); return ps_read_32(a) & 0xFFu; }
static void seam_put_long(uint32_t a, uint32_t v) { g_z3660_ran_seam_put++; census_hit(a); g_z3660_seam_calls++; g_z3660_seam_last = a; g_z3660_seam_lastval = v; ps_write_32(a, v); }
static void seam_put_word(uint32_t a, uint32_t v) { census_hit(a); g_z3660_seam_calls++; g_z3660_seam_last = a; g_z3660_seam_lastval = v; ps_write_32(a, v & 0xFFFFu); }
static void seam_put_byte(uint32_t a, uint32_t v) { census_hit(a); ps_write_32(a, v & 0xFFu); }

/* --------------------------------------------------- the register window: RTG + SCSI/floppy ---- */
static uint32_t reg_get_long(uint32_t a)
{
    uint32_t v;
    g_z3660_ran_reg_get++;
    census_hit(a);
#ifdef Z3660_BANK_PROBE_HANDLER
    /* Bisection: the dispatch proven, the handler suspect. Returns a fixed value so nothing in the
       OCM path runs. If the boot survives this, the blx and the table are fine and the fault is in
       z3660_board_read_32 / sh_read_rtg. If it still reboots, the fault is the call itself. */
    (void)a; (void)v;
    return 0u;
#else
    return z3660_board_read_32(a, &v) ? v : 0xFFFFFFFFu;
#endif
}
static uint32_t reg_get_word(uint32_t a)
{
    uint32_t v;
    census_hit(a);
    return z3660_board_read_32(a, &v) ? (v & 0xFFFFu) : 0xFFFFu;
}
static uint32_t reg_get_byte(uint32_t a)
{
    uint32_t v;
    census_hit(a);
    return z3660_board_read_32(a, &v) ? (v & 0xFFu) : 0xFFu;
}
static void reg_put_long(uint32_t a, uint32_t v) { g_z3660_ran_reg_put++; census_hit(a); (void)z3660_board_write_32(a, v); }
static void reg_put_word(uint32_t a, uint32_t v) { census_hit(a); (void)z3660_board_write_32(a, v & 0xFFFFu); }
static void reg_put_byte(uint32_t a, uint32_t v) { census_hit(a); (void)z3660_board_write_32(a, v & 0xFFu); }

static const z3660_page_ops_t page_ram = {
    (uintptr_t)ram_get_long,  (uintptr_t)ram_get_word,  (uintptr_t)ram_get_byte,
    (uintptr_t)ram_put_long,  (uintptr_t)ram_put_word,  (uintptr_t)ram_put_byte,
};
static const z3660_page_ops_t page_seam = {
    (uintptr_t)seam_get_long, (uintptr_t)seam_get_word, (uintptr_t)seam_get_byte,
    (uintptr_t)seam_put_long, (uintptr_t)seam_put_word, (uintptr_t)seam_put_byte,
};
static const z3660_page_ops_t page_regs = {
    (uintptr_t)reg_get_long,  (uintptr_t)reg_get_word,  (uintptr_t)reg_get_byte,
    (uintptr_t)reg_put_long,  (uintptr_t)reg_put_word,  (uintptr_t)reg_put_byte,
};

/* The table the generated code reads: 64 K entries, indexed by addr >> 16. */
uint32_t z3660_bank_table[65536] __attribute__((aligned(4096)));

static void fill_range(uint32_t from, uint32_t to, uint32_t entry)
{
    uint32_t p;
    for (p = from >> 16; p <= (to >> 16) && p < 65536u; p++)
        z3660_bank_table[p] = entry;
}

/* Fill the whole table from the guest memory map. Called once, from z3660_boards_init(), before
   the first guest instruction runs. */
void z3660_bank_table_init(void)
{
    uint32_t i;
    /* Plain link-time addresses, and they are the right ones: the image is LINKED at 0xff800000 and
       that is where it RUNS - core0 drops it at 0x30000000 and the MMU maps it to the link address
       ("[BOOT] Entry ff800000, code at 0x30000000"). Do NOT add CORE1_LOAD_BASE - CORE1_LINK_BASE
       here; that "correction" was tried and it breaks every entry in the table. */
    const uint32_t seam = (uint32_t)(uintptr_t)&page_seam;
    const uint32_t ram  = (uint32_t)(uintptr_t)&page_ram;

    /* Every page is SERVED, never left to fault. That is the whole point of the bank: an access the
       guest would have taken as a data abort becomes a call.

       This is the shape the port needs, and it took a wrong turn to find it: routing a trap page to
       a plain `*(volatile uint32_t *)a` inside a C handler puts the faulting load in a function
       entered through `blx`, and the data-abort handler cannot resume a guest access from there -
       the machine reset on the first register access of the boot ([Z3660] OVL=0 in a loop, never
       reaching [JIT:INT]). Only a handler that SERVES the access can work for a trap page.

       Default = seam (ps_read_32/ps_write_32, the same entry points the abort router uses, so the
       behaviour is identical and only the cost changes); RAM = a plain load/store; the RTG register
       window is repointed to page_regs by z3660_bank_table_set_rtg() at autoconfig. */
    for (i = 0; i < 65536u; i++)
        z3660_bank_table[i] = seam;

    fill_range(0x00000000u, 0x001FFFFFu, ram);   /* chip RAM, 2 MB                     */
    fill_range(0x07800000u, 0x07FFFFFFu, ram);   /* motherboard RAM, 8 MB              */
    fill_range(0x08000000u, 0x0FFFFFFFu, ram);   /* Z3 board RAM, guest view           */
    fill_range(0x40000000u, 0x47FFFFFFu, ram);   /* Z3 RAM window, 128 MB              */

    /* The RTG window keeps the SEAM default. It is a trap section of the MMU, and a call into
       ps_read_32 answers it exactly as the fault did. Do NOT point these pages at `ram`: that turns
       a register access into a plain load from DDR at $50000000, which is not backed by anything -
       measured as the guest resetting in a loop on OVL, never reaching autoconfig. The window is
       repointed to page_regs by z3660_bank_table_set_rtg() once the board is placed. */
}

/* The RTG window, once the guest has assigned it at autoconfig.

   ONLY the register part is served by function; everything the window maps as MEMORY stays a plain
   access and lets the MMU do its job. The window is 128 MB and the registers are 24 KB of it:

       +0x000000 .. +0x002000   RTG registers        -> page_regs (z3660_board_read_32)
       +0x002000 .. +0x006000   SCSI/floppy          -> page_regs (same register service)
       +0x006000 .. +0x100000   boot ROM and hole    -> page_regs (a register service too)
       +0x100000 .. +0x200000   SCSI bounce window   -> page_ram  (traps, not a register)
       +0x200000 .. +0x8000000  frame buffer         -> page_ram  (MMU -> 0x18000000)

   Sending the frame buffer through the seam would be the worst of both worlds: the guest's drawing
   loops would pay a ps_read_32 handshake per pixel on top of a mapping that already points at DDR.
   boards_z3660.c says the same thing from the other side ("the frame buffer half is memory and is
   mapped, so only the first two megabytes should arrive here"). */
void z3660_bank_table_set_rtg(uint32_t base, uint32_t reg_bytes)
{
    const uint32_t regs = (uint32_t)(uintptr_t)&page_regs;
    const uint32_t ram  = (uint32_t)(uintptr_t)&page_ram;
    uint32_t a;

    if (!base || (base & 0xFFFFu))
        return;                                   /* not configured, or not page aligned */

    /* The per-offset census buckets are relative to this window. */
    g_z3660_off_base = base;

    for (a = base; a < base + reg_bytes; a += 0x10000u)
        z3660_bank_table[a >> 16] = regs;

    /* Everything above the registers, up to the end of the window: plain memory. The bounce window
       is included on purpose - it is DDR reached through a trap section, and a plain access there
       faults exactly as it did without the bank. */
    for (a = base + 0x00100000u; a < base + 0x08000000u; a += 0x10000u)
        z3660_bank_table[a >> 16] = ram;
}

/* ---- Self-check ------------------------------------------------------------------------------

   The table is read by generated code that cannot complain, so the one moment a mistake in it can
   be reported is here, before the guest runs. 0 = ok, otherwise the number of the failed check. */
int z3660_bank_table_selfcheck(uint32_t base, uint32_t reg_bytes)
{
    const uint32_t regs = (uint32_t)(uintptr_t)&page_regs;
    const uint32_t ram  = (uint32_t)(uintptr_t)&page_ram;
    const uint32_t seam = (uint32_t)(uintptr_t)&page_seam;
    const z3660_page_ops_t *rp = &page_regs;
    uint32_t a;

    /* 1-6. the block fields sit at the offsets the emitter hardcodes */
    if ((uintptr_t)&rp->get_long != (uintptr_t)rp + Z3660_PAGE_GET_LONG) return 1;
    if ((uintptr_t)&rp->get_word != (uintptr_t)rp + Z3660_PAGE_GET_WORD) return 2;
    if ((uintptr_t)&rp->get_byte != (uintptr_t)rp + Z3660_PAGE_GET_BYTE) return 3;
    if ((uintptr_t)&rp->put_long != (uintptr_t)rp + Z3660_PAGE_PUT_LONG) return 4;
    if ((uintptr_t)&rp->put_word != (uintptr_t)rp + Z3660_PAGE_PUT_WORD) return 5;
    if ((uintptr_t)&rp->put_byte != (uintptr_t)rp + Z3660_PAGE_PUT_BYTE) return 6;

    /* 7-8. every block is populated */
    if (!rp->get_long || !rp->get_word || !rp->get_byte) return 7;
    if (!rp->put_long || !rp->put_word || !rp->put_byte) return 8;

    /* 9-13. the memory map is what the addresses that matter expect */
    /* The index is the page, i.e. address >> 16 - written as a shift and never as a literal. Typing
       the page number by hand is what made check 10 fail on $08000000 (page 0x800, not 0x080) and
       then check 16 fail on $07800000 (page 0x780, not 0x7800). Both tables were correct. */
#define PAGE(a) ((uint32_t)((a) >> 16))
    if (z3660_bank_table[PAGE(0x00000000u)] != ram)  return 9;   /* chip RAM          */
    if (z3660_bank_table[PAGE(0x08000000u)] != ram)  return 10;  /* Z3 board RAM      */
    if (z3660_bank_table[PAGE(0x07800000u)] != ram)  return 16;  /* motherboard RAM   */
    if (z3660_bank_table[PAGE(0x40000000u)] != ram)  return 17;  /* Z3 RAM window     */
    if (z3660_bank_table[PAGE(0xDFF00000u)] != seam) return 11;  /* chipset           */
    if (z3660_bank_table[PAGE(0x00F00000u)] != seam) return 12;  /* extended ROM      */
    if (z3660_bank_table[PAGE(0x00F80000u)] != seam) return 13;  /* Kickstart         */
#undef PAGE
    for (a = 0; a < 65536u; a++)
        if (z3660_bank_table[a] == 0u) return 14;    /* no zero entries, ever */

    /* 15. after filling, the pages covering the register area point at the register block */
    if (!base || (base & 0xFFFFu))
        return 0;
    for (a = base; a < base + reg_bytes; a += 0x10000u)
        if (z3660_bank_table[a >> 16] != regs) return 15;

    return 0;
}
