#ifndef Z3660_BANK_TABLE_H
#define Z3660_BANK_TABLE_H

#include <stdint.h>

/* The page table the JIT indexes instead of testing a range (see z3660_bank_table.c).
   64 K entries, one per 64 KB of guest address space, indexed by addr >> 16. */
extern uint32_t z3660_bank_table[65536];

/* Point every page at the plain-memory block. */
void z3660_bank_table_init(void);

/* Point the register pages of an RTG window at the register handlers. `base` is the window base the
   guest assigned at autoconfig, `reg_bytes` the size of the register area (0x6000 on this board).
   Re-starts from the plain table, so it is safe to call again if the guest reconfigures. */
void z3660_bank_table_set_rtg(uint32_t base, uint32_t reg_bytes);

/* Validate the table layout the JIT will index. 0 = ok, otherwise the failed check's number.
   Called right after filling, so a mistake is a boot message instead of a guest crash. */
int z3660_bank_table_selfcheck(uint32_t base, uint32_t reg_bytes);

/* ---- Which m68k units get the table call (see z3660_bank_units.c) --------------------------

   Marked by the data abort the first time a unit touches the window, consulted by the emitter when
   it builds that unit. One bit per 2 KB of m68k code. */
int  z3660_bank_unit_wants_table(uint32_t m68k_addr);
void z3660_bank_unit_mark(uint32_t m68k_addr);
uint32_t z3660_bank_units_marked(void);

/* Offsets of the handler pointers inside a page block, as UAEJIT's addrbank lays them out: the six
   function pointers come first, in the order get_long, get_word, get_byte, put_long, put_word,
   put_byte. The JIT loads one of them with a fixed offset chosen at emit time.

   Derived from uintptr_t rather than written as 0/8/16/24/32/40: those numbers are the 32-bit
   layout, and hardcoding them is the exact mistake the selfcheck caught on the host (it reported
   check=2, get_word, while the table itself was correct). z3660_bank_table_selfcheck() asserts
   these against the real struct at boot, so a change here without a change there is a boot
   message instead of a guest crash. */
#include <stdint.h>
#define Z3660_PAGE_GET_LONG  ((uint32_t)(0 * sizeof(uintptr_t)))
#define Z3660_PAGE_GET_WORD  ((uint32_t)(1 * sizeof(uintptr_t)))
#define Z3660_PAGE_GET_BYTE  ((uint32_t)(2 * sizeof(uintptr_t)))
#define Z3660_PAGE_PUT_LONG  ((uint32_t)(3 * sizeof(uintptr_t)))
#define Z3660_PAGE_PUT_WORD  ((uint32_t)(4 * sizeof(uintptr_t)))
#define Z3660_PAGE_PUT_BYTE  ((uint32_t)(5 * sizeof(uintptr_t)))

#endif /* Z3660_BANK_TABLE_H */
