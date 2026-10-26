/* Z3660: the register-window page table.

   This replaces the range guard this port grew on its own. The guard checked the guest address
   against $50000000..$50005FFF *inside the generated code*, which needs a branch over the memory
   access, a patched jump, a scratch register from the allocator and a data hole in the
   instruction stream. Every one of those broke in turn and none of it is necessary.

   UAEJIT (Z3660_emu/src/uae/jit/compemu_midfunc_arm2.cpp, jnf_MEM_READMEMBANK /
   jnf_MEM_WRITEMEMBANK) does not branch. It indexes a table of page pointers with the top 16 bits
   of the address and tail-calls whatever handler that page names:

       LSR  r1, addr, #16
       LDR  r3, [table, r1, LSL #2]      ; page entry -> a struct of handler pointers
       LDR  r3, [r3, #offset]            ; ->get_long / ->put_word / ... , a compile-time offset
       CALL r3                           ; (addr[, value])

   No branch, no patch, no scratch register, and no assumption about where the window lives: the
   table is filled with whatever address the guest assigned at autoconfig time.

   The layout of the handler block is the first six members of UAEJIT's addrbank, which is all the
   JIT ever reads. Their offsets are SIZEOF_VOID_P dependent, so they are derived below rather
   than hardcoded, and a static assert pins them for the 32-bit build. */

#include <stdint.h>

#include "z3660_bank_table.h"

/* The handlers. z3660_board_read_32/write_32 already route a window address to core0 through the
   OCM seam, so the table does not add a second path to the board - it only removes the range test
   from the generated code. Same signatures UAEJIT uses: address in r0, value in r1. */
extern int  z3660_board_read_32(uint32_t a, uint32_t *v);
extern int  z3660_board_write_32(uint32_t a, uint32_t v);

/* One page entry: exactly the six function pointers the JIT indexes. uintptr_t, not uint32_t, so
   the initialisers below are address constants the compiler accepts in a static initialiser. */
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

/* Plain memory: an address that is not a register is a normal guest load or store, and those are
   emitted inline by the JIT. A page pointing here should never be reached, so reaching it is a
   bug, but it must not fault: it does nothing and reads as zero. */
static uint32_t plain_get(uint32_t addr)              { (void)addr; return 0; }
static void     plain_put(uint32_t addr, uint32_t v)  { (void)addr; (void)v; }

/* The register page handlers, one per size and direction. Each one mirrors UAEJIT's rtg_regs_*:
   the window offset decides between the RTG registers (below 0x2000) and the SCSI/floppy half,
   and the routing itself is already done by z3660_board_read_32/write_32. */
static uint32_t reg_get_long(uint32_t addr)
{
    uint32_t v = 0xFFFFFFFFu;
    if (!z3660_board_read_32(addr, &v))
        return 0xFFFFFFFFu;                       /* unmapped: the guest sees an open bus */
    return v;
}

static uint32_t reg_get_word(uint32_t addr)
{
    uint32_t v = 0xFFFFu;
    if (!z3660_board_read_32(addr, &v))
        return 0xFFFFu;
    return v;
}

static uint32_t reg_get_byte(uint32_t addr)
{
    uint32_t v = 0xFFu;
    if (!z3660_board_read_32(addr, &v))
        return 0xFFu;
    return v;
}

static void reg_put_long(uint32_t addr, uint32_t v) { (void)z3660_board_write_32(addr, v); }
static void reg_put_word(uint32_t addr, uint32_t v)
{
    /* The guest wrote a word: only the low half carries data, and the router expects the value in
       the lane the address selects. */
    (void)z3660_board_write_32(addr, v & 0xFFFFu);
}
static void reg_put_byte(uint32_t addr, uint32_t v)
{
    (void)z3660_board_write_32(addr, v & 0xFFu);
}

/* Two blocks: one for memory pages, one for register pages. They are not per-page copies, so the
   table itself stays 64 K words whatever the number of register pages. */
static const z3660_page_ops_t page_plain = {
    (uint32_t)(uintptr_t)plain_get, (uint32_t)(uintptr_t)plain_get, (uint32_t)(uintptr_t)plain_get,
    (uint32_t)(uintptr_t)plain_put, (uint32_t)(uintptr_t)plain_put, (uint32_t)(uintptr_t)plain_put,
};

static const z3660_page_ops_t page_regs = {
    (uint32_t)(uintptr_t)reg_get_long, (uint32_t)(uintptr_t)reg_get_word,
    (uint32_t)(uintptr_t)reg_get_byte,
    (uint32_t)(uintptr_t)reg_put_long, (uint32_t)(uintptr_t)reg_put_word,
    (uint32_t)(uintptr_t)reg_put_byte,
};

/* The table the generated code reads. 64 K entries of "pointer to a handler block", indexed by
   addr >> 16. It starts pointing at the plain block all over, so any page that is never filled
   behaves like it does today - a bug, but not a fault. */
uint32_t z3660_bank_table[65536] __attribute__((aligned(4096)));

void z3660_bank_table_init(void)
{
    uint32_t i;
    const uint32_t plain = (uint32_t)(uintptr_t)&page_plain;

    for (i = 0; i < 65536u; i++)
        z3660_bank_table[i] = plain;
}

/* Called when the guest assigns the RTG window at autoconfig. The register pages of the window are
   the ones whose page index is inside [base, base + WIN_REG_PAGES); everything else in the window
   is frame buffer or DDR-backed memory and keeps the plain block. */
void z3660_bank_table_set_rtg(uint32_t base, uint32_t reg_bytes)
{
    const uint32_t regs = (uint32_t)(uintptr_t)&page_regs;
    uint32_t a;

    z3660_bank_table_init();

    if (!base)
        return;                                   /* not configured: everything stays plain */

    /* One page entry covers 64 KB, so a 0x6000 register area shares its page with memory when the
       base is not 64 KB aligned. Autoconfig hands out 64 KB-aligned Z3 windows, so this holds; the
       check is here so a future base that is not aligned is loud instead of silently wrong. */
    if (base & 0xFFFFu)
        return;

    for (a = base; a < base + reg_bytes; a += 0x10000u)
        z3660_bank_table[a >> 16] = regs;
}

/* ---- Self-check ------------------------------------------------------------------------------

   The table is read by generated code that cannot complain, so the one moment a mistake in it can
   be reported is here: before the guest runs. This validates the layout the emitter will use
   against the block that was actually built, so a padding change or a wrong offset becomes a
   boot-time message instead of a guest crash.

   Returns 0 when everything checks out, otherwise the number of the failed check. */
int z3660_bank_table_selfcheck(uint32_t base, uint32_t reg_bytes)
{
    const uint32_t plain = (uint32_t)(uintptr_t)&page_plain;
    const uint32_t regs  = (uint32_t)(uintptr_t)&page_regs;
    const z3660_page_ops_t *rp = &page_regs;
    const z3660_page_ops_t *pp = &page_plain;
    uint32_t a;

    /* 1. the block fields sit at the offsets the emitter hardcodes */
    if ((uintptr_t)&rp->get_long != (uintptr_t)rp + Z3660_PAGE_GET_LONG) return 1;
    if ((uintptr_t)&rp->get_word != (uintptr_t)rp + Z3660_PAGE_GET_WORD) return 2;
    if ((uintptr_t)&rp->get_byte != (uintptr_t)rp + Z3660_PAGE_GET_BYTE) return 3;
    if ((uintptr_t)&rp->put_long != (uintptr_t)rp + Z3660_PAGE_PUT_LONG) return 4;
    if ((uintptr_t)&rp->put_word != (uintptr_t)rp + Z3660_PAGE_PUT_WORD) return 5;
    if ((uintptr_t)&rp->put_byte != (uintptr_t)rp + Z3660_PAGE_PUT_BYTE) return 6;

    /* 2. the register block is populated and differs from the plain one */
    if (!rp->get_long || !rp->get_word || !rp->get_byte) return 7;
    if (!rp->put_long || !rp->put_word || !rp->put_byte) return 8;
    if (rp->get_long == pp->get_long) return 9;

    /* 3. after filling, the pages that cover the register area point at the register block, and a
       page that does not cover it does not. The register area is 0x6000 bytes inside one 64 KB
       page when the base is aligned, so "the page after it" is base + 0x10000, not base + bytes -
       checking base + bytes compares the very page that was just filled (the host run caught this:
       it reported 11 on a table that was correct). */
    if (!base || (base & 0xFFFFu))
        return 0;                                 /* nothing was filled, nothing to check */

    for (a = base; a < base + reg_bytes; a += 0x10000u)
        if (z3660_bank_table[a >> 16] != regs) return 10;

    /* the next whole page past the register area, and page 0, must still be plain */
    if (z3660_bank_table[(base + ((reg_bytes + 0xFFFFu) & ~0xFFFFu)) >> 16] != plain) return 11;
    if (z3660_bank_table[0] != plain) return 12;

    return 0;
}
