#include "Emu68_ARM_emit.h"
#include <stdint.h>
/*
    Copyright © 2019 Michal Schulz <michal.schulz@gmx.de>
    https://github.com/michalsc

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#include "support.h"
#include "M68k.h"
#include "RegisterAllocator.h"
/* Z3660_JIT_BANK_RTG lives here: always defined on an ARMv7 seam target, so the register window
   is served by a call in every build instead of depending on a -D nobody passes. */
#include "config.h"

/* The four z3660_bank_skip() call sites live in code that is compiled unconditionally (they sit
   right before the access so the branch cannot cover the address computation), so the no-op has to
   exist OUTSIDE this block too. Putting it inside made the bank-off build fail with
   "implicit declaration of z3660_bank_skip". */
#if !defined(Z3660_JIT_BANK_RTG)
static inline uint32_t *z3660_bank_skip(uint32_t *ptr) { return ptr; }
#endif

#if defined(Z3660_BANK_STEP1C)
/* STEP 1C: reserve the instruction slots the bank's range test and table call will occupy, filled
   with the canonical ARM no-op (mov r0, r0 -> 0xe1a00000). Nothing reads or branches to them, so
   the image must behave exactly like STEP 1B - if it does not, the extra code SIZE in the unit is
   what breaks it, not the code's meaning. That is a real candidate: the unit lives in a 256-insn
   budget with a guard, and a longer unit is a different shape for the JIT's own machinery. */
#define Z3660_BANK_PAD_N 0
static inline uint32_t *z3660_bank_pad(uint32_t *ptr)
{
    /* USE THE ARCHITECTURAL NOP, NOT `mov r0, r0`.

       0xe1a00000 is the ARMv4/v5 "NOP idiom": the hardware treats it as a MOV of r0 onto itself. It
       is harmless to the VALUE of r0 but it is still a MOV, and r0 is a live guest register at this
       point in the emitted unit - r0 is the argument register the plain access is about to use. The
       architectural NOP (ARMv6K+, 0xe320f000, encoded `nop {0}`) writes no register at all and
       cannot be mistaken for a data operation by anything downstream.

       This is the one difference that can explain "one NOP breaks the machine": an instruction that
       pretends to be inert but is actually a write to a live register. */
    for (int i = 0; i < Z3660_BANK_PAD_N; i++)
        *ptr++ = 0xe320f000u;                  /* nop {0} - architectural, touches no register */
    return ptr;
}
#else
static inline uint32_t *z3660_bank_pad(uint32_t *ptr) { return ptr; }
#endif

#if (defined(EMU68_BANK_FASTPATH) || defined(Z3660_JIT_BANK_RTG)) && !defined(__aarch64__)
#if !defined(CHIPSET_BACKEND)
#error "EMU68_BANK_FASTPATH / Z3660_JIT_BANK_RTG need the seam backend (ps_read_*/ps_write_*)"
#endif
#if defined(EMU68_BANK_FASTPATH)
#include "amiga_memmap.h"   /* only the static-address branch needs amiga_is_fixed_bank_addr() */
#endif
extern unsigned int ps_read_8(unsigned int address);
extern unsigned int ps_read_16(unsigned int address);
extern unsigned int ps_read_32(unsigned int address);
extern void ps_write_8(unsigned int address, unsigned int data);
extern void ps_write_16(unsigned int address, unsigned int data);
extern void ps_write_32(unsigned int address, unsigned int data);

asm(
"       .text                                     \n"
"       .arm                                      \n"
"       .balign 4                                 \n"
/* --- reads: r0 carries the result, so r1-r3 are the caller's to get back --- */
"       .globl  emu68_jit_bank_r8                 \n"
"       .type   emu68_jit_bank_r8,%function       \n"
"emu68_jit_bank_r8:                               \n"
"       push    {r1, r2, r3, r4, r12, lr}         \n"
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
"       bl      ps_read_8                         \n"
"       mov     sp, r4                            \n"
"       msr     cpsr_f, r12                       \n"
"       pop     {r1, r2, r3, r4, r12, pc}         \n"
"       .globl  emu68_jit_bank_r16                \n"
"       .type   emu68_jit_bank_r16,%function      \n"
"emu68_jit_bank_r16:                              \n"
"       push    {r1, r2, r3, r4, r12, lr}         \n"
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
"       bl      ps_read_16                        \n"
"       mov     sp, r4                            \n"
"       msr     cpsr_f, r12                       \n"
"       pop     {r1, r2, r3, r4, r12, pc}         \n"
"       .globl  emu68_jit_bank_r32                \n"
"       .type   emu68_jit_bank_r32,%function      \n"
"emu68_jit_bank_r32:                              \n"
"       push    {r1, r2, r3, r4, r12, lr}         \n"
/* Z3660_GATE_TRACE: write a breadcrumb to the diag page (0x3F000000, DEVICE, always mapped) so the
   last thing the gate did survives a hang. Word 8 = stage, 9 = address, 10 = sp, 11 = value.
   Stage 1: entered. 2: about to call ps_read_32. 3: back. 4: about to pop.
   The page is written with plain str: it is DEVICE, no cache maintenance needed, and it must be a
   store that cannot fault, or the probe becomes the bug. */
#if defined(Z3660_GATE_TRACE)
"       movw    r3, #0x0000                       \n"
"       movt    r3, #0x3f00                       \n"
"       add     r3, r3, #32                       \n"
"       mov     r12, r0                           \n"    /* stash the address */
"       str     r12, [r3, #4]                     \n"    /* word 9  = addr  */
"       str     sp,  [r3, #8]                     \n"    /* word 10 = sp    */
"       ldr     r1,  [r3, #16]                    \n"    /* word 12 = calls */
"       add     r1, r1, #1                        \n"
"       str     r1,  [r3, #16]                    \n"
"       mov     r1, #1                            \n"
"       str     r1,  [r3]                         \n"    /* word 8  = stage 1 */
"       mov     r0, r12                           \n"
#endif
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
#if defined(Z3660_GATE_TRACE)
"       movw    r1, #0x0000                       \n"
"       movt    r1, #0x3f00                       \n"
"       mov     r2, #2                            \n"
"       str     r2, [r1, #32]                     \n"          /* stage 2 */
#endif
"       bl      ps_read_32                        \n"
"       mov     sp, r4                            \n"
#if defined(Z3660_GATE_TRACE)
"       movw    r1, #0x0000                       \n"
"       movt    r1, #0x3f00                       \n"
"       mov     r2, #3                            \n"
"       str     r2, [r1, #32]                     \n"          /* stage 3 */
"       str     r0, [r1, #44]                     \n"          /* word 11 = value */
/* Ring of the last 8 (addr,value) pairs at words 20..35 (byte 80..143), indexed by the call
   counter. This is what makes a wrong value traceable: the 68k side logs every register write
   it makes, so a mismatch between what the guest wrote and what the gate hands back names the
   register. r1 is page+32 here, hence the -32 fold into the offsets (80-32=48, 84-32=52). */
"       ldr     r2, [r1, #4]                      \n"          /* the address */
"       ldr     r3, [r1, #16]                     \n"          /* the call counter */
"       and     r3, r3, #7                        \n"
"       add     r3, r1, r3, lsl #3                \n"          /* 8 bytes per slot */
"       str     r2, [r3, #48]                     \n"          /* word 20 + 2*i */
"       str     r0, [r3, #52]                     \n"          /* word 21 + 2*i */
#endif
"       msr     cpsr_f, r12                       \n"
"       pop     {r1, r2, r3, r4, r12, pc}         \n"
"       .globl  emu68_jit_bank_w8                 \n"
"       .type   emu68_jit_bank_w8,%function       \n"
"emu68_jit_bank_w8:                               \n"
"       push    {r2, r3, r4, r12, lr}             \n"
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
"       bl      emu68_bank_bw_w8                  \n"
"       mov     sp, r4                            \n"
"       msr     cpsr_f, r12                       \n"
"       pop     {r2, r3, r4, r12, pc}             \n"
"       .globl  emu68_jit_bank_w16                \n"
"       .type   emu68_jit_bank_w16,%function      \n"
"emu68_jit_bank_w16:                              \n"
"       push    {r2, r3, r4, r12, lr}             \n"
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
"       bl      emu68_bank_bw_w16                 \n"
"       mov     sp, r4                            \n"
"       msr     cpsr_f, r12                       \n"
"       pop     {r2, r3, r4, r12, pc}             \n"
"       .globl  emu68_jit_bank_w32                \n"
"       .type   emu68_jit_bank_w32,%function      \n"
"emu68_jit_bank_w32:                              \n"
"       push    {r2, r3, r4, r12, lr}             \n"
"       mrs     r12, cpsr                         \n"
"       mov     r4, sp                            \n"
"       bic     sp, sp, #7                        \n"
"       bl      emu68_bank_bw_w32                 \n"
"       mov     sp, r4                            \n"
"       msr     cpsr_f, r12                       \n"
"       pop     {r2, r3, r4, r12, pc}             \n"
);
extern void emu68_jit_bank_r8(void),  emu68_jit_bank_r16(void), emu68_jit_bank_r32(void);
extern void emu68_jit_bank_w8(void),  emu68_jit_bank_w16(void), emu68_jit_bank_w32(void);

static uint32_t bank_gate_addr(uint8_t size, int is_write)
{
    if (is_write)
        return (uint32_t)(uintptr_t)(size == 1 ? emu68_jit_bank_w8
                                   : size == 2 ? emu68_jit_bank_w16
                                               : emu68_jit_bank_w32);
    return (uint32_t)(uintptr_t)(size == 1 ? emu68_jit_bank_r8
                               : size == 2 ? emu68_jit_bank_r16
                                           : emu68_jit_bank_r32);
}

static inline int bank_reg_ok(uint8_t r) { return r <= 12 && r != 9 && r != 11; }


#if !defined(EMU68_BANK_FASTPATH)
/* Only the static-address branch of the JIT uses these two, and that branch is EMU68_BANK_FASTPATH. */
#else
static uint32_t *emit_bank_load(uint32_t *ptr, uint8_t size, uint32_t addr, uint8_t dest)
{
    const uint16_t frame = (dest == 0) ? (1 << 14) : ((1 << 0) | (1 << 14));
    *ptr++ = push(frame);
    *ptr++ = movw_immed_u16(0, addr & 0xffff);
    *ptr++ = movt_immed_u16(0, addr >> 16);      /* every bank has a nonzero high half */
    *ptr++ = ldr_offset(15, 14, 4);              /* ldr lr, [pc, #4] -> the .word below */
    *ptr++ = blx_cc_reg(ARM_CC_AL, 14);
    *ptr++ = b_cc(ARM_CC_AL, 2);                 /* ARM.h convention: N=2 skips one word */
    *ptr++ = BE32(bank_gate_addr(size, 0));      /* DATA word: BE32, not INSN_TO_LE */
    if (dest != 0)
    {
        *ptr++ = mov_reg(dest, 0);               /* before the pop: the pop restores r0 */
        *ptr++ = pop(frame);
    }
    else
        *ptr++ = pop(frame);
    return ptr;
}

static uint32_t *emit_bank_store(uint32_t *ptr, uint8_t size, uint32_t addr, uint8_t val)
{
    const uint16_t frame = (1 << 0) | (1 << 1) | (1 << 14);
    *ptr++ = push(frame);
    if (val != 1)
        *ptr++ = mov_reg(1, val);
    *ptr++ = movw_immed_u16(0, addr & 0xffff);
    *ptr++ = movt_immed_u16(0, addr >> 16);
    *ptr++ = ldr_offset(15, 14, 4);
    *ptr++ = blx_cc_reg(ARM_CC_AL, 14);
    *ptr++ = b_cc(ARM_CC_AL, 2);
    *ptr++ = BE32(bank_gate_addr(size, 1));
    *ptr++ = pop(frame);
    return ptr;
}
#endif  /* !EMU68_BANK_FASTPATH */

#if defined(Z3660_BANK_STEP1D)
/* STEP 1D callee. Reached by `blx` from the GENERATED code, so it must behave like any AAPCS
   function and must never fault: it only counts and prints, and returns 0. Bounded printing,
   because a boot makes thousands of these calls. */
volatile uint32_t g_z3660_probe_calls;
volatile uint32_t g_z3660_probe_last;
volatile uint32_t g_z3660_probe_first;
volatile uint32_t g_z3660_probe_lr_ok;
volatile uint32_t g_z3660_probe_lr_bad;
volatile uint32_t g_z3660_probe_lr_bad_last;
volatile uint32_t g_z3660_probe_cpsr_last;
#endif

/* Shared with jit_r10c.c: how many units outgrew their hole. */
uint32_t g_z3660_unit_overrun_hits;
#if defined(Z3660_BANK_STEP1D)
static int g_z3660_dummy_after;

uint32_t z3660_bank_probe(uint32_t addr)
{
    /* Records where lr points when the call is made. If it is a JIT address (0x30xxxxxx) the parking
       worked; anything else means the register the caller parked lr in was already carrying something
       else by the time the call happened. Counting only - no kprintf inside the JIT. */
    uint32_t lr, cpsr;
    asm volatile("mov %0, lr" : "=r"(lr));
    asm volatile("mrs %0, cpsr" : "=r"(cpsr));

    g_z3660_probe_calls++;
    g_z3660_probe_last = addr;
    if (g_z3660_probe_first == 0u)
        g_z3660_probe_first = addr;
    if ((lr & 0xff000000u) == 0x30000000u)
        g_z3660_probe_lr_ok++;
    else {
        g_z3660_probe_lr_bad++;
        g_z3660_probe_lr_bad_last = lr;
    }
    g_z3660_probe_cpsr_last = cpsr;
    return 0;
}
#endif

#if defined(Z3660_BANK_EA_TRACE)
volatile uint32_t g_z3660_ea_trace_n;
#endif

#if defined(Z3660_JIT_BANK_RTG)
/* The page table the generated access sequence indexes (z3660_bank_table.c). Declared here, before
   anything that emits a reference to it. */
#include "z3660_bank_table.h"
extern uint32_t z3660_bank_table[65536];

/* ---- Z3660: the service register window, served by a call instead of a data abort --------------

   The window is $50000000 + 0x0000..0x5FFF: 0x0000-0x1FFF are the RTG registers, 0x2000-0x5FFF the
   SCSI/floppy ones (WIN_REG_PAGES). Everything above it is memory (the bounce from 0x80000, the frame
   buffer from 0x200000) and must keep its plain access, so the test is an exact range, not the 16 MB
   around it.

   Only the plain effective-address forms use this path: a pre- or post-indexed access also carries
   the address writeback in the same instruction, and skipping the instruction (which is what the
   branch does) would lose it. Those keep trapping - they are not what the driver's regs[cmd]
   accesses compile to.

   The block is emitted by emit_aerr_guard_end(), i.e. AFTER the memory access, so the fast path
   stays a straight line: a memory access pays `sub`, `cmp` and a not-taken branch, while a register
   access takes that branch, does the same push/call/pop the static bank path does, and falls out with
   the value already in place. */
/* "No destination register". NOT 0: r0 is a perfectly normal destination for a load (it is the
   most common one), so using 0 as the sentinel silently skipped the move that copies the bank's
   return value into the guest's register. */
#define Z3660_BANK_NO_DEST  0xffu

#define Z3660_BANK_LO_IMM   0x205u   /* imm12: 0x05 ror 4  -> 0x50000000 */
#define Z3660_BANK_SIZE_IMM 0xA06u   /* imm12: 0x06 ror 20 -> 0x00006000 */

/* Bisecting the hang: with Z3660_BANK_RTG_ONLY the guard covers only the RTG registers
   (0x0000-0x1FFF, the 8 KB the display driver hits in its inner loops) and the SCSI/floppy half
   keeps trapping. If the boot survives this and dies with the full $6000, the fault is in the
   SCSI/floppy access pattern, not in the RTG one. */
#if defined(Z3660_BANK_RTG_ONLY)
#undef  Z3660_BANK_SIZE_IMM
#define Z3660_BANK_SIZE_IMM 0x802u   /* imm12: 0x02 ror 20 -> 0x00002000 */
#endif

static struct {
    uint32_t *slot;      /* the branch the guard emitted, patched by the end */
    uint32_t *skip;      /* the branch over the access, patched by guard_end() */
    uint8_t   addr_reg;  /* scratch holding (effective address - $50000000) */
    uint8_t   val_reg;   /* destination (read) or value register (write)    */
    uint8_t   size;
    uint8_t   is_write;
    uint8_t   open;
} g_z3660_bank_call;

/* (the old skip hook lived here; the table version has nothing to skip - see z3660_bank_skip
   further down, which is a no-op) */

static inline uint32_t *z3660_bank_guard(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t index,
                                        uint8_t shift, int32_t offset, int is_write,
                                        uint8_t val_reg, int allow_bank)
{
    (void)size; (void)base; (void)index; (void)shift; (void)offset;
    (void)is_write; (void)val_reg; (void)allow_bank;
    return ptr;
}

/* ---- The page table (replaces the range guard) ---------------------------------------------

   The previous design tested the guest address against $50000000..$50005FFF inside the generated
   code: a branch over the memory access, a patched jump, a scratch register from the allocator and
   a data hole in the instruction stream. Each of those broke in turn, and the gate the range test
   guarded was measured never to be entered at all (calls=0 while the boot still hung), so the whole
   mechanism cost code and bought nothing.

   UAEJIT already solves this without branching (Z3660_emu jnf_MEM_READMEMBANK/WRITEMEMBANK): it
   indexes a table of page pointers with the top 16 bits of the address and tail-calls the handler
   that page names.

       LSR   tmp, addr, #16
       LDR   tmp, [table, tmp, LSL #2]     ; the page's handler block
       LDR   tmp, [tmp, #handler_offset]   ; get_long / put_word / ..., a compile-time offset
       BLX   tmp                           ; (addr[, value]) - AAPCS

   No branch, no patch, no allocator, and no assumption about where the window is: the table holds
   whatever base the guest assigned at autoconfig time.

   One call is emitted where the ldr/str used to be, so there is no fast path to fall through and
   nothing to skip. `emit_aerr_guard` above deliberately emits nothing and the two skip/end hooks
   below are no-ops, so the four call sites in the access emitters stay as they are. */
static inline uint32_t *z3660_bank_table_call(uint32_t *ptr, uint32_t addr_reg, uint8_t val_reg,
                                              uint8_t size, int is_write)
{
    const uint8_t tmp = (uint8_t)REG_EMIT_TMP;             /* r9: reserved by -ffixed-r9 */
    const uint16_t frame = is_write ? ((1u << 0) | (1u << 1) | (1u << 14))
                                    : ((val_reg == 0) ? (1u << 14) : ((1u << 0) | (1u << 14)));
    /* The handler offset inside the page block, as z3660_bank_table.h lays it out. */
    uint32_t which = (size == 4) ? 0u : (size == 2) ? 1u : 2u;
    static const uint32_t field[6] = {
        Z3660_PAGE_GET_LONG, Z3660_PAGE_GET_WORD, Z3660_PAGE_GET_BYTE,
        Z3660_PAGE_PUT_LONG, Z3660_PAGE_PUT_WORD, Z3660_PAGE_PUT_BYTE
    };
    if (is_write)
        which += 3u;

    *ptr++ = push(frame);
    if (is_write && val_reg != 1)
        *ptr++ = mov_reg(1, val_reg);                      /* value into r1 before r0 is reused */
    *ptr++ = mov_reg(0, addr_reg);                         /* the address into r0 */
    *ptr++ = lsr_immed(tmp, 0, 16);                        /* tmp = addr >> 16 */
    *ptr++ = ldr_offset(15, 12, 4);                        /* ldr ip, [pc, #4] -> table base word */
    *ptr++ = ldr_regoffset(12, 12, tmp, LSL, 2);           /* ip = table[addr >> 16] */
    *ptr++ = ldr_offset(12, tmp, field[which]);            /* tmp = handler */
    *ptr++ = b_cc(ARM_CC_AL, 2);                           /* skip the base word */
    *ptr++ = BE32((uint32_t)(uintptr_t)z3660_bank_table);
    *ptr++ = blx_cc_reg(ARM_CC_AL, tmp);
    if (!is_write && val_reg != 0)
        *ptr++ = mov_reg(val_reg, 0);                      /* the result, before the pop */
    *ptr++ = pop(frame);
    return ptr;
}

static inline uint32_t *z3660_bank_skip(uint32_t *ptr) { return ptr; }
static inline uint32_t *z3660_bank_guard_end(uint32_t *ptr) { return ptr; }

/* ---- STEP 1 of the bank emitter: the SAME access, and no stack at all -------------------------

   Four attempts at putting a frame around this access failed, and the last one explained why: in
   this port the ARM's sp IS the guest's A7 ("A[7] is THE live stack pointer"), and M68k_Translator
   emits `push(0)` at the top of every unit with no `mov sp, ...` before it. So sp cannot be moved by
   the bank: the translator would go on pushing against a pointer it does not expect, and the first
   `pop` it emits faults in un-mapped section 0 (measured: insn=e8bd0430, far=00000400).

   Hence this step emits the native access and nothing else - no frame, no call, no address rewrite.

   The offset handling is NOT optional, and getting it wrong is what made the first version of this
   step fail: ldr_offset/ldrh_offset/ldrb_offset encode the displacement in 12 bits, so an offset of
   0x2290 becomes 0x0290 and the access silently reads a different register. The register window runs
   to 0x5FFF and the driver's own accesses are at 0x2008..0x2290, i.e. every one of them is over the
   limit. This mirrors the two big-offset branches of the native path exactly:
     32-bit / byte, offset outside [-4095, 4095]  ->  movw/movt reg_d16, offset ; ldr/ldrb [base, reg_d16]
     16-bit,  offset outside [-255, 255]          ->  movw/movt reg_d16, offset ; ldrh  [base, reg_d16]
   The register form takes the offset as a value, so there is no truncation.

   size == 0 is LEA: it wants the address, not the memory, and keeps the native path. */
static inline uint32_t *z3660_bank_load_offset(uint32_t *ptr, uint8_t size, uint8_t base,
                                               int32_t offset, uint8_t dest, uint8_t reg_d16)
{
    /* Bring-up trace: the registers this function is actually handed, which is the one thing the
       unit dump cannot show (it shows the RESULT, after the allocator has already renumbered
       everything). Bounded, and only while Z3660_BANK_EA_TRACE is defined. */
#if defined(Z3660_BANK_EA_TRACE)
    {
        extern volatile uint32_t g_z3660_ea_trace_n;
        if (g_z3660_ea_trace_n < 40u) {
            g_z3660_ea_trace_n++;
            kprintf("[Z3660:EA] #%u size=%u base=r%u dest=r%u off=%d reg_d16=r%u\n",
                    (unsigned)g_z3660_ea_trace_n, (unsigned)size, (unsigned)base,
                    (unsigned)dest, (int)offset, (unsigned)reg_d16);
        }
    }
#endif
    switch (size) {
        case 4:
            if (offset > -4096 && offset < 4096) {
                *ptr++ = ldr_offset(base, dest, offset);
            } else {
                *ptr++ = movw_immed_u16(reg_d16, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(reg_d16, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(reg_d16, 0xffff);
                *ptr++ = ldr_regoffset(base, dest, reg_d16, UXTW, 0);
            }
            break;
        case 2:
            if (offset > -256 && offset < 256) {
                *ptr++ = ldrh_offset(base, dest, offset);
            } else {
                *ptr++ = movw_immed_u16(reg_d16, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(reg_d16, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(reg_d16, 0xffff);
                *ptr++ = ldrh_regoffset(base, dest, reg_d16);
            }
            break;
        case 1:
            if (offset > -4096 && offset < 4096) {
                *ptr++ = ldrb_offset(base, dest, offset);
            } else {
                *ptr++ = movw_immed_u16(reg_d16, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(reg_d16, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(reg_d16, 0xffff);
                *ptr++ = ldrb_regoffset(base, dest, reg_d16, 0);
            }
            break;
        default:
            break;
    }
    return ptr;
}

/* ---- STEP 2: serve the access from the page table -------------------------------------------

   Bring-up counters, read from the dispatch loop (never printed from here: this runs while the
   guest is stopped mid-unit). `fallback` counts the accesses the allocator could not serve and
   `emitted` the ones that did go through the table - the only two numbers that say whether this
   path is doing anything at all. */
uint32_t g_z3660_bank_emitted = 0;
/* Per-unit budget. Measured: the unit at m68k 00f8025c came out at 2080 bytes against the 2048
   the allocator reserves, over by 32 - exactly the cost of a few blx blocks - and running into
   the next unit was what killed the boot. Every call this block emits is counted against the
   unit, and once the budget is gone the plain access is used instead. Serving most accesses is
   enough; running out of room is not survivable. */
uint32_t g_z3660_bank_unit_calls = 0;
uint32_t g_z3660_bank_fallback = 0;

/* Non-zero: dump the ARM words emitted for the translated unit that contains this m68k address,
   once. Read in jit_r10c.c and cleared there.
   0x00F00006 is the `move.w #$7fff,$Dff096` - the first custom-chip write, and where the
   bank-enabled images stop. 0x00F00000 covered only the `ori.w #$0700,sr`, which emits no memory
   access at all (its unit is identical with the bank on and off). */
uint32_t g_z3660_bank_dump_lo = 0x00F00006u;

/* The sequence:

     mov  svX, r1..r3, r12           ; whatever the call destroys that the guest owns (see below)
     mov  r0, <effective address>    ; the handler's only argument (uint32_t f(uint32_t a))
     lsr  page, r0, #16              ; page number
     ldr  page, [pc, #4]             ; the table base, as a pc-relative literal
     .word z3660_bank_table
     ldr  page, [page, page, lsl #2] ; the page block
     ldr  fn,   [page, #Z3660_PAGE_*]; the handler, offset fixed at emit time
     blx  fn                         ; the value comes back in r0
     mov  dest, r0                   ; the guest's destination
     mov  r1..r3, r12, sv0..svp      ; and everything back

   No stack: in this port the ARM sp IS the guest A7 and the translator emits push(0) at the top of
   every unit, so anything the bank pushes lands where the translator does not expect.

   Every scratch comes from RA_AllocARMRegister, which guarantees the register is not mapped to any
   m68k register, and freeing them restores the allocator exactly. r9 is NOT usable (REG_EMIT_TMP:
   the translated code writes it - measured, A7 came back as 0x30400002). r12 is saved explicitly
   because it is REG_PC: the translator advances it per instruction and dumps it to m68k->PC at unit
   end, so a clobbered r12 writes a bogus PC and the unit exits to the wrong place.

   The translator saves r4-r11 itself (mask = RA_GetChangedMask() & 0xfff0 at unit end), which is
   exactly why this only has to worry about r0-r3 and r12. */
static inline uint32_t *z3660_bank_load_via_table(uint32_t *ptr, uint8_t size, uint8_t base,
                                                  int32_t offset, uint8_t dest, uint8_t reg_d16)
{
    const uint32_t field = (size == 4) ? Z3660_PAGE_GET_LONG
                         : (size == 2) ? Z3660_PAGE_GET_WORD
                                       : Z3660_PAGE_GET_BYTE;
    uint8_t page = RA_AllocARMRegister(&ptr);
    uint8_t fn   = RA_AllocARMRegister(&ptr);

    /* RA_AllocARMRegister() can hand back the SAME register twice - it evicts an m68k mapping
       through the LRU when the pool runs dry, it does not keep a set of what it has given out. If
       page == fn the emitted block destroys its own index: `lsr fn,addr,#16; ldr fn,[pc]` overwrites
       the page number with the table base, and `ldr fn,[fn,fn,lsl#2]` then indexes the table with
       the table's own address. Measured on the board exactly like that (`ldr r6,[r6,r6,lsl#2]`,
       then a blx into nowhere). Take a third register instead; if there is none either, take the
       plain access. */
    if (page != 0xff && fn == page) {
        fn = RA_AllocARMRegister(&ptr);
        if (fn == page) {
            if (fn != 0xff) RA_FreeARMRegister(&ptr, fn);
            RA_FreeARMRegister(&ptr, page);
            g_z3660_bank_fallback++;
            return z3660_bank_load_offset(ptr, size, base, offset, dest, reg_d16);
        }
    }

    /* page and fn are written by this block (`lsr page,addr,#16`, `ldr fn,[pc]`). If the allocator
       handed back a register that is mapped to a guest value, those writes destroy it and the guest
       reboots - the same class of bug as parking lr in a live register. Refuse rather than corrupt. */
    if ((page != 0xff && RA_IsARMRegisterMapped(page)) ||
        (fn   != 0xff && RA_IsARMRegisterMapped(fn))) {
        if (page != 0xff) RA_FreeARMRegister(&ptr, page);
        if (fn   != 0xff) RA_FreeARMRegister(&ptr, fn);
        g_z3660_bank_fallback++;
        return z3660_bank_load_offset(ptr, size, base, offset, dest, reg_d16);
    }

    if (page == 0xff || fn == 0xff) {
        /* No scratch left: the plain access, with the full offset handling. Bare ldr_offset would
           truncate an offset like $DFF096 to 12 bits and read the wrong address. */
        if (page != 0xff) RA_FreeARMRegister(&ptr, page);
        if (fn   != 0xff) RA_FreeARMRegister(&ptr, fn);
        g_z3660_bank_fallback++;
        return z3660_bank_load_offset(ptr, size, base, offset, dest, reg_d16);
    }

    /* What the call destroys and the guest may own. r0 is the argument and is consumed on purpose.
       r1-r3 and r12 are saved ONLY IF a m68k register is living in them: saving unconditionally
       needs four more ARM registers than the allocator has (nine exist, and reg_d16, the address
       temp, the base and the destination are already taken), which is exactly the exhaustion that
       made the first version of this function fall back every time.
       r12 is REG_PC: the translator advances it per instruction and dumps it to m68k->PC at unit
       end, so a clobbered one writes a bogus PC. It is always worth saving if it is mapped. */
    {
        static const uint8_t caller_saved[4] = { 1, 2, 3, REG_PC };
        uint8_t save_in[4] = { 0xff, 0xff, 0xff, 0xff };
        uint8_t need = 0;

        for (int i = 0; i < 4; i++)
            if (RA_IsARMRegisterMapped(caller_saved[i])) need = 1;

        if (need) {
            for (int i = 0; i < 4; i++) {
                if (RA_IsARMRegisterMapped(caller_saved[i])) {
                    save_in[i] = RA_AllocARMRegister(&ptr);
                    /* RA_AllocARMRegister does not track what it handed out: it can return `page`
                       or `fn` again, which this block is already using. Measured on the board as
                       endless reboots: `mov save,r1` wrote into the register holding the page
                       index, the `lsr` below overwrote it, and the restore then put the page
                       number into the guest's r1. Every register this block owns must be distinct. */
                    int clash = (save_in[i] == 0xff || save_in[i] == page || save_in[i] == fn ||
                                 save_in[i] == base || save_in[i] == dest || save_in[i] == reg_d16);
                    for (int j = 0; j < i && !clash; j++)
                        if (save_in[j] == save_in[i]) clash = 1;
                    if (clash) {
                        if (save_in[i] != 0xff) RA_FreeARMRegister(&ptr, save_in[i]);
                        save_in[i] = 0xff;
                    }
                    if (save_in[i] == 0xff) {
                        /* Cannot save them all: give back what we took and take the plain access,
                           with the full offset handling. A missing save corrupts the guest; a slow
                           access does not. */
                        for (int j = 0; j < 4; j++)
                            if (save_in[j] != 0xff) RA_FreeARMRegister(&ptr, save_in[j]);
                        RA_FreeARMRegister(&ptr, fn);
                        RA_FreeARMRegister(&ptr, page);
                        g_z3660_bank_fallback++;
                        return z3660_bank_load_offset(ptr, size, base, offset, dest, reg_d16);
                    }
                }
            }
            for (int i = 0; i < 4; i++)
                if (save_in[i] != 0xff)
                    *ptr++ = mov_reg(save_in[i], caller_saved[i]);
        }

        /* The effective address into r0, same two shapes as the native path so it is identical. */
        if (offset == 0) {
            *ptr++ = mov_reg(0, base);
        } else if (offset > 0 && offset <= 255) {
            *ptr++ = add_immed(0, base, (uint16_t)offset);
        } else if (offset < 0 && offset >= -255) {
            *ptr++ = sub_immed(0, base, (uint16_t)(-offset));
        } else {
            *ptr++ = movw_immed_u16(reg_d16, (uint16_t)(offset & 0xffff));
            if ((offset >> 16) & 0xffff)
                *ptr++ = movt_immed_u16(reg_d16, (uint16_t)((offset >> 16) & 0xffff));
            else if (offset < 0)
                *ptr++ = movt_immed_u16(reg_d16, 0xffff);
            *ptr++ = add_reg(0, base, reg_d16, LSL, 0);
        }

        /* page = addr >> 16, then the table comes from a literal and the INDEX must survive it.

           The obvious shape
               lsr page, addr, #16
               ldr page, [pc]          ; page = &z3660_bank_table
               ldr page, [page, page, lsl #2]
           is wrong: the second instruction overwrites `page` with the table address, so the third
           indexes the table with the table's own address. Measured on the board: it emits
           `ldr r5,[r5,r5,lsl#2]` and the guest jumps to PC=0 - this is why STEP 2 never booted
           while STEP 1 (no table at all) did.

           So the literal goes into `fn`, which is not in use yet, and `page` keeps the index:
               lsr page, addr, #16
               ldr fn, [pc]
               ldr page, [fn, page, lsl #2]
           `fn` is reloaded with the handler pointer on the next instruction, so nothing is lost. */
        *ptr++ = lsr_immed(page, 0, 16);                       /* page = addr >> 16             */
        /* Despite the parameter names in ARM.h, ldr_offset(a, b, off) emits `ldr b,[a,#off]`: the
           first argument lands in bits 16-19, which for the LDR encoding is Rn - the BASE. Every
           other call site in this file uses it that way (ldr_offset(base, dest, offset)), so keep
           that order here: `ldr fn, [pc, #0]`. */
        *ptr++ = ldr_offset(15, fn, 0);                        /* fn   = &z3660_bank_table      */
        /* b_cc(cc, offset) already subtracts 2 (superinc/ARM.h: `(offset - 2)`), i.e. it takes the
           displacement in instructions from the branch itself, not from pc. Land two instructions
           ahead (A+8) to step over the literal word sitting at A+4: offset 2. */
        *ptr++ = b_cc(ARM_CC_AL, 2);                           /* skip the literal word         */
        /* The table's own address, as the linker resolved it. NO REBASING: the image is linked at
           0xff800000 and runs from 0xff800000 - core0 drops it at 0x30000000 and the MMU maps that
           to the link address ("[BOOT] Entry ff800000, code at 0x30000000"). Subtracting
           CORE1_LINK_BASE and adding CORE1_LOAD_BASE here was tried and is wrong: it points the
           literal at an address the code does not execute from. */
        *ptr++ = BE32((uint32_t)(uintptr_t)z3660_bank_table);
        *ptr++ = ldr_regoffset(page, fn, page, LSL, 2);        /* page = table[page]            */
        *ptr++ = ldr_offset(page, fn, (int16_t)field);         /* fn = page->get_long/...       */
        *ptr++ = blx_cc_reg(ARM_CC_AL, fn);

        if (dest != Z3660_BANK_NO_DEST)
            *ptr++ = mov_reg(dest, 0);                         /* the value, before r0 goes back */

        for (int i = 0; i < 4; i++)
            if (save_in[i] != 0xff) {
                *ptr++ = mov_reg(caller_saved[i], save_in[i]);
                RA_FreeARMRegister(&ptr, save_in[i]);
            }
    }

    RA_FreeARMRegister(&ptr, fn);
    RA_FreeARMRegister(&ptr, page);
    g_z3660_bank_emitted++;

    return ptr;
}

#endif  /* Z3660_JIT_BANK_RTG */

#endif  /* EMU68_BANK_FASTPATH */


#if !defined(__aarch64__)
extern int32_t _pc_rel;

/* ---- Z3660: the STATIC register bank ------------------------------------------------
   This is the mechanism MiniMig/PiStorm actually uses (EMU68_BANK_FASTPATH): when the access is an
   absolute long and the address is a translate-time constant, the whole access is REPLACED by a
   call to the gate - no ldr/str that faults, no cmp, no branch that can miss. The runtime test we
   tried first (sub/cmp/blo around a real ldr) emits both paths and therefore can still execute the
   faulting instruction when the branch lands wrong, which is what hangs the boot in 00f80162.

   Only the register window qualifies: 0x50000000-0x50005FFF, which the guest reaches with a
   literal (the driver's REG_ZZ_* are #defines on that base). */
#define Z3660_BANK_BASE 0x50000000u
#define Z3660_BANK_END  0x50006000u

static inline int z3660_reg_is_bank(uint32_t addr)
{
    return addr >= Z3660_BANK_BASE && addr < Z3660_BANK_END;
}

#if !defined(Z3660_JIT_BANK_RTG)
/* The static bank is compiled out; the two call sites below are inside #if Z3660_JIT_BANK_RTG,
   but bank_gate_addr() is not, so the helper needs a stub for the bank-off build. */
static inline uint32_t *z3660_bank_static(uint32_t *ptr, uint8_t size, uint32_t addr,
                                          uint8_t reg, int is_write)
{
    (void)size; (void)addr; (void)reg; (void)is_write;
    return ptr;
}
#else
/* movw/movt the address, load the gate, call it. Result or value goes through r0/r1.
   `is_write` picks the gate table; the value register has to survive, hence the push frame. */
static uint32_t *z3660_bank_static(uint32_t *ptr, uint8_t size, uint32_t addr,
                                   uint8_t reg, int is_write)
{
    const uint16_t frame = is_write ? ((1u << 0) | (1u << 1) | (1u << 14))
                                    : ((reg == 0) ? (1u << 14) : ((1u << 0) | (1u << 14)));

    *ptr++ = push(frame);
    if (is_write)
        *ptr++ = mov_reg(1, reg);          /* the value, before r0 takes the address */
    *ptr++ = movw_immed_u16(0, addr & 0xffff);
    *ptr++ = movt_immed_u16(0, addr >> 16);
    *ptr++ = ldr_offset(15, 14, 4);        /* ldr lr, [pc, #4] */
    *ptr++ = blx_cc_reg(ARM_CC_AL, 14);
    *ptr++ = b_cc(ARM_CC_AL, 2);           /* skip the data word */
    *ptr++ = BE32(bank_gate_addr(size, is_write));
    if (!is_write && reg != 0)
        *ptr++ = mov_reg(reg, 0);          /* before the pop: it may restore r0 */
    *ptr++ = pop(frame);
    return ptr;
}
#endif  /* Z3660_JIT_BANK_RTG */

static inline uint32_t *emit_aerr_guard(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t index,
                                        uint8_t shift, int32_t offset, int is_write,
                                        uint8_t val_reg, int allow_bank)
{
#if defined(Z3660_JIT_BANK_RTG)
    return z3660_bank_guard(ptr, size, base, index, shift, offset, is_write, val_reg, allow_bank);
#else
    (void)size; (void)base; (void)index; (void)shift; (void)offset; (void)is_write;
    (void)val_reg; (void)allow_bank;
    return ptr;
#endif
}

/* Closes the block the guard may have opened: the access itself has been emitted by now. */
static inline uint32_t *emit_aerr_guard_end(uint32_t *ptr)
{
#if defined(Z3660_JIT_BANK_RTG)
    return z3660_bank_guard_end(ptr);
#else
    return ptr;
#endif
}

static uint32_t *emit_aerr_static(uint32_t *ptr, uint8_t size, uint32_t addr, int is_write)
{
    (void)size; (void)addr; (void)is_write;
    return ptr;
}
#else
static inline uint32_t *emit_aerr_guard(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t index,
                                        uint8_t shift, int32_t offset, int is_write,
                                        uint8_t val_reg, int allow_bank)
{
    (void)size; (void)base; (void)index; (void)shift; (void)offset; (void)is_write;
    (void)val_reg; (void)allow_bank;
    return ptr;
}
static inline uint32_t *emit_aerr_guard_end(uint32_t *ptr) { return ptr; }
static inline uint32_t *emit_aerr_static(uint32_t *ptr, uint8_t size, uint32_t addr, int is_write)
{
    (void)size; (void)addr; (void)is_write;
    return ptr;
}
#endif

static inline __attribute__((always_inline)) uint32_t * load_s16_ext32(uint32_t *ptr, uint8_t reg, int16_t s16)
{
#ifdef __aarch64__
    if (s16 & 0x8000)
        *ptr++ = movn_immed_u16(reg, ~s16, 0);
    else
        *ptr++ = movw_immed_u16(reg, s16);
#else
    if (s16 >= -256 && s16 < 0)
        *ptr++ = mvn_immed_u8(reg, ~s16);
    else {
        *ptr++ = movw_immed_u16(reg, s16);
        if (s16 & 0x8000)
            *ptr++ = movt_immed_u16(reg, 0xffff);
    }
#endif
    return ptr;
}

/* The plain native access for (d16,An): exactly what the translator emits when the bank is off.
   No scratch register, so it is also the safe bail-out when the allocator cannot spare one. */
static inline uint32_t *load_reg_from_addr_offset_plain(uint32_t *ptr, uint8_t size,
                                                       uint8_t base, uint8_t reg, int32_t offset)
{
    switch (size)
    {
        case 4:
            if (offset > -4096 && offset < 4096)
                *ptr++ = ldr_offset(base, reg, offset);
            else
            {
                *ptr++ = movw_immed_u16(REG_EMIT_TMP, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(REG_EMIT_TMP, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(REG_EMIT_TMP, 0xffff);
                *ptr++ = ldr_regoffset(base, reg, REG_EMIT_TMP, UXTW, 0);
            }
            break;
        case 2:
            if (offset > -256 && offset < 256)
                *ptr++ = ldrh_offset(base, reg, offset);
            else
            {
                *ptr++ = movw_immed_u16(REG_EMIT_TMP, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(REG_EMIT_TMP, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(REG_EMIT_TMP, 0xffff);
                *ptr++ = ldrh_regoffset(base, reg, REG_EMIT_TMP);
            }
            break;
        default:
            break;
    }
    return ptr;
}

static inline __attribute__((always_inline)) uint32_t * load_reg_from_addr_offset(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t reg, int32_t offset, uint8_t offset_32bit)
{
    uint8_t reg_d16 = RA_AllocARMRegister(&ptr);

    int free_base = 0;

    if (base == 0xff)
    {
        free_base = 1;
        base = RA_AllocARMRegister(&ptr);
        *ptr++ = mov_immed_u8(base, 0); /* A32: no zero register - upstream's mov_reg(base, 31) encodes garbage here */
    }

    /* `base` may come in as the very register the allocator just handed back for reg_d16: the
       caller maps the guest's address register, the pool runs dry, and __int_arm_alloc_reg returns
       one that is already in use (it evicts an m68k mapping through the LRU). When that happens the
       offset is materialised INTO the base register - emit_aerr_guard() does exactly that with
       `movw reg_d16, offset` - and every subsequent use of `base` addresses the offset instead of
       the memory.

       Measured on the board (build 3f1e356a, the anchor at +08/+0c proves this function emitted the
       block): `ldr r0,[fp,#0x24]` loaded the base into r0, then `movw r2,#16` set the offset and
       `mov r4,r2` copied *that* as the effective address - a read from address 16, bus error,
       yellow screen. So take a different register for the offset whenever they collide. */
    if (reg_d16 == base)
    {
        uint8_t alt = RA_AllocARMRegister(&ptr);
        if (alt != 0xff && alt != base)
            reg_d16 = alt;
        else
        {
            if (alt != 0xff)
                RA_FreeARMRegister(&ptr, alt);
            /* Nothing to spare: emit the plain native access, which needs no scratch. */
            if (free_base)
                RA_FreeARMRegister(&ptr, base);
            return load_reg_from_addr_offset_plain(ptr, size, base, reg, offset);
        }
    }

    ptr = emit_aerr_guard(ptr, size, base, 0xff, 0, offset, 0, reg, 1);

#if defined(Z3660_JIT_BANK_RTG) && defined(Z3660_BANK_STEP1D)
    /* STEP 1D: CALL INTO C FROM THE EMITTED CODE, with the plain access kept exactly as it is.

       This is the step that answers "does a blx from the generated code work at all". The callee
       (z3660_bank_probe) only counts and prints; it returns nothing the guest uses, and the plain
       access that follows is byte-identical to the image that boots. If this boots, the mechanics of
       calling C from the JIT are sound and the bank can be wired in. If it does not, no amount of
       table logic matters until that is fixed.

       Registers: the callee is a normal AAPCS function, so r0-r3 and r12 are clobbered. r0 is loaded
       with the effective address for the callee to report; r1-r3 and r12 are saved only when a guest
       value lives in them, exactly as the table path does. NOTE: no `push` - sp IS the guest's A7
       here, which is why this uses mov into allocator registers. */
    if (size != 0)
    {
        /* Call into C from the generated code, with everything the JIT owns left alone.

           Three rules, each one learned from an image that failed:

           1. r12 is REG_PC, not spare. Parking lr there destroyed the guest's PC and the next unit
              started at a garbage address - that is exactly the "Undefined LineB" that appeared once
              this was tried. Never touch r9..r12.
           2. Asking RA_AllocARMRegister for three registers made it evict m68k mappings, emitting
              flush code into its own stream while this function was filling another one. Snapshot
              the allocator first so nothing is evicted mid-block, then KEEP the register allocated
              until the end of the unit: handing it back with RA_RestoreState told the allocator it
              was free, so the plain access emitted right after this block could take the same
              register and the parked lr would be gone by the time it is restored.
           3. The unit ends with `bx lr` and its prologue does not save lr, so lr must be parked
              across the call - in an allocator register, never on the guest's stack (sp IS A7).

           Everything else that might be live (r1, r2, r9..r12, the guest's own registers) is not
           touched at all. */
        struct RA_Snapshot snap;
        RA_SaveState(&snap);            /* only to guarantee no eviction while emitting below */

        uint8_t lrreg = RA_AllocARMRegister(&ptr);

        if (lrreg == 0xff || lrreg >= 9u || lrreg == base || lrreg == reg || lrreg == reg_d16 ||
            base == 0 || reg == 0)
        {
            /* No safe register, or a guest value lives in r0 (which the call clobbers): take the
               plain access. A fallback costs speed, never correctness. */
            if (lrreg != 0xff) RA_FreeARMRegister(&ptr, lrreg);
            RA_RestoreState(&snap);     /* nothing emitted, so the snapshot is still valid */
            g_z3660_bank_fallback++;
        }
        else
        {
            *ptr++ = mov_reg(lrreg, 14);             /* park lr */

            if (offset == 0)
                *ptr++ = mov_reg(0, base);
            else if (offset > 0 && offset <= 255)
                *ptr++ = add_immed(0, base, (uint16_t)offset);
            else if (offset < 0 && offset >= -255)
                *ptr++ = sub_immed(0, base, (uint16_t)(-offset));
            else {
                /* Wide offset: build it in the lr register, already parked and dead until the end. */
                *ptr++ = movw_immed_u16(lrreg, (uint16_t)(offset & 0xffff));
                if ((offset >> 16) & 0xffff)
                    *ptr++ = movt_immed_u16(lrreg, (uint16_t)((offset >> 16) & 0xffff));
                else if (offset < 0)
                    *ptr++ = movt_immed_u16(lrreg, 0xffff);
                *ptr++ = add_reg(0, base, lrreg, LSL, 0);
            }

            /* The literal has to live in a caller-saved register that is dead across the call: r3
               qualifies (r0-r3 and r12 are the AAPCS clobber list) and the plain access that follows
               reloads whatever it needs. */
            *ptr++ = ldr_offset(15, 3, 0);
            *ptr++ = b_cc(ARM_CC_AL, 2);
            *ptr++ = BE32((uint32_t)(uintptr_t)z3660_bank_probe);
            *ptr++ = blx_cc_reg(ARM_CC_AL, 3);

            *ptr++ = mov_reg(14, lrreg);             /* lr back: the unit ends with bx lr */
            /* NOT freed and NOT restored: the register stays reserved until the unit is finished, so
               no code emitted after this block can take it. Leaking one register per call site inside
               a unit is the price; the allocator has eight of them and the budget caps the block. */
            g_z3660_bank_emitted++;
        }

        ptr = z3660_bank_load_offset(ptr, size, base, offset, reg, reg_d16);
        RA_FreeARMRegister(&ptr, reg_d16);
        if (free_base)
            RA_FreeARMRegister(&ptr, base);
        return ptr;
    }
#endif

#if defined(Z3660_JIT_BANK_RTG) && defined(Z3660_BANK_STEP2)
    /* STEP 2: route the access through the page table, but ONLY inside the register window.
       Why a range test and not the table for everything: the table can serve any page (ram_get_long
       is a plain ldr), but sending every access through it would change the whole emulator in one
       go. The window is what the bank exists for and where the driver's hot loop lives.

       The test has to be at run time - the window base is assigned by the guest at autoconfig, so
       no address here is a translate-time constant. Shape:

           t = base + offset
           sub  t, t, #$50000000          ; offset into the window (wraps, so unsigned works)
           cmp  t, #$6000
           bcs  Lfast                     ; outside -> the plain access
           <table call, which uses t as the address>
           b    Lend
         Lfast:
           <plain ldr/ldrh/ldrb>
         Lend:

       A memory access pays the add, the sub, the cmp and a not-taken branch; a register access
       takes them and never executes a real ldr against $5xxxxxxx, which is the point.

       Both branches are emitted forward with their displacement known at the end of the block - no
       patching and no holes in the stream, which is what made earlier attempts fragile. */
    if (size != 0)
    {
        uint8_t t = RA_AllocARMRegister(&ptr);
        /* The block uses t (address), plus page and fn inside z3660_bank_load_via_table(). If the
           allocator hands back a register that is mapped to a guest value, those writes destroy it -
           and the guest reboots. This is the same mistake as `mov r5, lr` in STEP 1D, with two
           registers instead of one. Refuse the fast path instead of corrupting the guest. */
        if (t != 0xff && RA_IsARMRegisterMapped(t)) {
            RA_FreeARMRegister(&ptr, t);
            t = 0xff;
        }
        if (t != 0xff) {
            /* RA_AllocARMRegister() can hand back a register that is ALREADY in use - it evicts an
               m68k mapping through the LRU when the pool runs dry. Here that matters twice over:
               `base` may be a mapped guest register, and `reg_d16` was allocated before this point,
               so either can collide with what we are about to write.

               If reg_d16 IS the base register, materialising the offset into it destroys the base
               before the add that needs it - and the plain-access fallback then reads from the
               offset value itself (seen on the board: `movw r2, #16` followed by `ldr r0, [r2]`,
               a read from address 16). Steal a fresh register for the offset instead. */
            uint8_t off_reg = reg_d16;
            uint8_t off_extra = 0xff;
            if (off_reg == base || off_reg == t) {
                off_extra = RA_AllocARMRegister(&ptr);
                if (off_extra == 0xff || off_extra == base || off_extra == t)
                {
                    /* No register to spare: give up on the table for this access. Free what we
                       took and fall through to the plain native sequence, which needs no scratch. */
                    if (off_extra != 0xff)
                        RA_FreeARMRegister(&ptr, off_extra);
                    RA_FreeARMRegister(&ptr, t);
                    goto bank_step2_bail;
                }
                off_reg = off_extra;
            }
            *ptr++ = mov_reg(t, base);
            if (offset != 0) {
                if (offset > 0 && offset <= 255)
                    *ptr++ = add_immed(t, t, (uint16_t)offset);
                else if (offset < 0 && offset >= -255)
                    *ptr++ = sub_immed(t, t, (uint16_t)(-offset));
                else {
                    *ptr++ = movw_immed_u16(off_reg, (uint16_t)(offset & 0xffff));
                    if ((offset >> 16) & 0xffff)
                        *ptr++ = movt_immed_u16(off_reg, (uint16_t)((offset >> 16) & 0xffff));
                    else if (offset < 0)
                        *ptr++ = movt_immed_u16(off_reg, 0xffff);
                    *ptr++ = add_reg(t, base, off_reg, LSL, 0);
                }
            }
            /* t = effective address. Wrap it into the window and compare unsigned. */
            *ptr++ = sub_immed(t, t, (uint16_t)Z3660_BANK_LO_IMM);
            *ptr++ = cmp_immed(t, (uint16_t)Z3660_BANK_SIZE_IMM);
            uint32_t *bfast = ptr;
            *ptr++ = b_cc(ARM_CC_CS, 0);                       /* outside -> patched below   */

            /* Inside: t holds the address minus the window base, which is what the page index
               wants. z3660_bank_load_via_table() gets it as its base with offset 0, and if the
               allocator cannot serve it, falls back to the plain access USING THESE ARGUMENTS -
               which would then address the wrong place. So it gets the ORIGINAL base and offset
               instead, and builds the address itself (one add more, only on the slow path). */
#if defined(Z3660_BANK_STEP2_RANGE_ONLY)
            /* Bisection: range test + plain access, NO call. If this boots, the branch and the two
               paths are fine and the fault is the blx itself. */
            (void)z3660_bank_load_via_table;
#else
            ptr = z3660_bank_load_via_table(ptr, size, base, offset, reg, reg_d16);
#endif

            uint32_t *bend = ptr;
            *ptr++ = b_cc(ARM_CC_AL, 0);                       /* skip the plain access      */

            uint32_t *fast = ptr;
            /* The plain access must handle offsets that do not fit in 12 bits - $DFF096 does not,
               and writing ldr_offset(base, reg, 0xDFF096) here truncated it to 0x096 and read chip
               RAM instead of DMACON. z3660_bank_load_offset() already has that logic (verified in
               the step-1 image), so use it instead of a second copy. */
            ptr = z3660_bank_load_offset(ptr, size, base, offset, reg, reg_d16);

            /* Patch both forward branches. b_cc already subtracts 2 internally, and bfast/fast/bend/
               ptr are uint32_t* so their differences are already in instructions: pass them as is. */
            *bfast = b_cc(ARM_CC_CS, (int32_t)(fast - bfast));
            *bend  = b_cc(ARM_CC_AL, (int32_t)(ptr - bend));

            RA_FreeARMRegister(&ptr, t);
            if (off_extra != 0xff)
                RA_FreeARMRegister(&ptr, off_extra);
            RA_FreeARMRegister(&ptr, reg_d16);
            if (free_base)
                RA_FreeARMRegister(&ptr, base);
            return ptr;
        }
        RA_FreeARMRegister(&ptr, t);
        /* fall through: allocator exhausted, emit the plain access */
    }
bank_step2_bail:
    /* size == 0 (LEA) or no register: the plain access. */
    if (size != 0)
    {
        ptr = z3660_bank_load_offset(ptr, size, base, offset, reg, reg_d16);
        RA_FreeARMRegister(&ptr, reg_d16);
        if (free_base)
            RA_FreeARMRegister(&ptr, base);
        return ptr;
    }
#endif

#if defined(Z3660_JIT_BANK_RTG) && defined(Z3660_BANK_STEP1B)
    /* STEP 1B: the table is FILLED, and the emitted code TOUCHES it - but never calls through it.
       The access is EXACTLY the step-1 plain access (z3660_bank_load_offset) and the ONLY thing
       added is NOP padding - no table read, no register allocation, no branch. Any earlier version
       of this step also read table[page] into a scratch register "to check the table was reachable";
       that is not a NOP, it changed the allocator's register assignment for the whole unit, and it
       is what kept breaking the boot. A step that claims to prove "the slots cost nothing" must not
       contain a single instruction that does something.

         boots -> padding is harmless, the slots are reserved, next step is the range test + call;
         hangs -> the SIZE of the emitted unit is what matters (the JIT has a per-unit byte budget),
                  not the meaning of the code. */
    if (size != 0)
    {
        ptr = z3660_bank_load_offset(ptr, size, base, offset, reg, reg_d16);
        /* PAD AT THE END, not in the middle. In the middle the padding sits between the address
           computation and the access it feeds, so it lengthens the live range of the address
           register across twelve instructions; at the end it is dead code after everything the
           access needed has been produced. It also keeps the access's own offsets identical to the
           image that boots. */
        ptr = z3660_bank_pad(ptr);
        RA_FreeARMRegister(&ptr, reg_d16);
        if (free_base)
            RA_FreeARMRegister(&ptr, base);
        return ptr;
    }
#endif

#if defined(Z3660_JIT_BANK_RTG) && !defined(Z3660_BANK_STEP2) && !defined(Z3660_BANK_STEP1B)
    /* STEP 1 only (Z3660_BANK_STEP2 off): the access still goes through z3660_bank_load_offset(),
       which emits the native instruction with the full offset handling. This was the ddb167fb image
       that booted, and it is what the control run confirmed: with the bank path taken out
       entirely the machine boots, so the fault is in the code this branch emits. */
    if (size != 0)
    {
        ptr = z3660_bank_load_offset(ptr, size, base, offset, reg, reg_d16);
        RA_FreeARMRegister(&ptr, reg_d16);
        if (free_base)
            RA_FreeARMRegister(&ptr, base);
        return ptr;
    }
#endif

#ifndef __aarch64__
    if (size == 0 ||
        (size == 2 && (offset < -255 || offset > 255)) ||
        (offset < -4095 || offset > 4095))
    {
        if (offset_32bit) {
            *ptr++ = movw_immed_u16(reg_d16, offset);
            if ((offset >> 16) & 0xffff) {
                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
            }
        } else {
            *ptr++ = movw_immed_u16(reg_d16, offset);
            if (offset & 0x8000)
                *ptr++ = movt_immed_u16(reg_d16, 0xffff);
        }
    }
#endif

    ptr = z3660_bank_skip(ptr);
    switch (size)
    {
        case 4:
#ifdef __aarch64__
            if (offset == 0)
                *ptr++ = ldr_offset(base, reg, 0);
            else if (offset > -256 && offset < 256)
                *ptr++ = ldur_offset(base, reg, offset & 0x1ff);
            else if (offset > 0 && offset < 16384 && (offset & 3) == 0)
                *ptr++ = ldr_offset(base, reg, offset);
            else {
                if (offset_32bit) {
                    if ((offset & 0xffff) != 0) {
                        *ptr++ = movw_immed_u16(reg_d16, offset);
                        if ((offset >> 16) & 0xffff) {
                            *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                        }
                    } else {
                        if ((offset >> 16) & 0xffff)
                        {
                            *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                        }
                        else
                        {
                            *ptr++ = mov_reg(reg_d16, 31);
                        }
                    }
                }
                else {
                    if (offset > 0)
                        *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                    else
                        *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                }
                *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                *ptr++ = ldr_offset(reg_d16, reg, 0);
            }
#else
                if (offset > -4096 && offset < 4096)
                    *ptr++ = ldr_offset(base, reg, offset);
                else
                    *ptr++ = ldr_regoffset(base, reg, reg_d16, UXTW, 0);
#endif
                break;
            case 2:
#ifdef __aarch64__
                if (offset > -256 && offset < 256)
                    *ptr++ = ldurh_offset(base, reg, offset & 0x1ff);
                else if (offset >= 0 && offset < 8192 && (offset & 1) == 0)
                    *ptr++ = ldrh_offset(base, reg, offset);
                else {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                            }
                        }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                    *ptr++ = ldrh_offset(reg_d16, reg, 0);
                }
#else
                if (offset > -256 && offset < 256)
                    *ptr++ = ldrh_offset(base, reg, offset);
                else
                    *ptr++ = ldrh_regoffset(base, reg, reg_d16);
#endif
                break;
            case 1:
#ifdef __aarch64__
                if (offset > -256 && offset < 256)
                    *ptr++ = ldurb_offset(base, reg, offset);
                else if (offset >= 0 && offset < 4096)
                    *ptr++ = ldrb_offset(base, reg, offset);
                else {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                            }
                        }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                    *ptr++ = ldrb_offset(reg_d16, reg, 0);
                }
#else
                if (offset > -4096 && offset < 4096)
                    *ptr++ = ldrb_offset(base, reg, offset);
                else
                    *ptr++ = ldrb_regoffset(base, reg, reg_d16, 0);
#endif
                break;
            case 0:
#ifdef __aarch64__
                if (offset > -4096 && offset < 4096)
                {
                    if (offset < 0)
                        *ptr++ = sub_immed(reg, base, -offset);
                    else
                        *ptr++ = add_immed(reg, base, offset);
                }
                else
                {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                            }
                        }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg, base, reg_d16, LSL, 0);
                }
#else
                *ptr++ = add_reg(reg, base, reg_d16, LSL, 0);
#endif
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
            }

    ptr = emit_aerr_guard_end(ptr);
    RA_FreeARMRegister(&ptr, reg_d16);

    if (free_base)
        RA_FreeARMRegister(&ptr, base);

    return ptr;
}

static inline __attribute__((always_inline)) uint32_t * load_reg_from_addr(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t reg, uint8_t index, uint8_t shift)
{
    int free_base = 0;

    if (base == 0xff)
    {
        free_base = 1;
        base = RA_AllocARMRegister(&ptr);
        *ptr++ = mov_immed_u8(base, 0); /* A32: no zero register - upstream's mov_reg(base, 31) encodes garbage here */
    }

    ptr = emit_aerr_guard(ptr, size, base, index, shift, 0, 0, reg, 1);

    if (index == 0xff)
    {
        switch (size)
        {
            case 4:
                *ptr++ = ldr_offset(base, reg, 0);
                break;
            case 2:
                *ptr++ = ldrh_offset(base, reg, 0);
                break;
            case 1:
                *ptr++ = ldrb_offset(base, reg, 0);
                break;
            case 0:
                *ptr++ = mov_reg(reg, base);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
    }
    else
    {
        uint8_t tmp = 0xff;
#ifdef __aarch64__
        tmp = RA_AllocARMRegister(&ptr);
        switch (size)
        {
            case 4:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = ldr_offset(tmp, reg, 0);
                break;
            case 2:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = ldrh_offset(tmp, reg, 0);
                break;
            case 1:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = ldrb_offset(tmp, reg, 0);
                break;
            case 0:
                *ptr++ = add_reg(reg, base, index, LSL, shift);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
        RA_FreeARMRegister(&ptr, tmp);
#else
        ptr = z3660_bank_skip(ptr);
        switch (size)
        {
            case 4:
                *ptr++ = ldr_regoffset(base, reg, index, UXTW, shift);
                break;
            case 2:
                if (shift) {
                    tmp = RA_AllocARMRegister(&ptr);
                    *ptr++ = lsl_immed(tmp, index, shift);
                    *ptr++ = ldrh_regoffset(base, reg, tmp);
                    RA_FreeARMRegister(&ptr, tmp);
                } else {
                    *ptr++ = ldrh_regoffset(base, reg, index);
                }
                break;
            case 1:
                *ptr++ = ldrb_regoffset(base, reg, index, shift);
                break;
            case 0:
                *ptr++ = add_reg(reg, base, index, LSL, shift);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
#endif
    }

    ptr = emit_aerr_guard_end(ptr);
    if (free_base)
        RA_FreeARMRegister(&ptr, base);

    return ptr;
}

static inline __attribute__((always_inline)) uint32_t * store_reg_to_addr_offset(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t reg, int32_t offset, uint8_t offset_32bit)
{
    uint8_t reg_d16 = RA_AllocARMRegister(&ptr);
    int free_base = 0;

    if (base == 0xff)
    {
        free_base = 1;
        base = RA_AllocARMRegister(&ptr);
        *ptr++ = mov_immed_u8(base, 0); /* A32: no zero register - upstream's mov_reg(base, 31) encodes garbage here */
    }

    ptr = emit_aerr_guard(ptr, size, base, 0xff, 0, offset, 1, reg, 1);

#ifndef __aarch64__
    if (size == 0 ||
        (size == 2 && (offset < -255 || offset > 255)) ||
        (offset < -4095 || offset > 4095))
    {
        if (offset_32bit) {
            *ptr++ = movw_immed_u16(reg_d16, offset);
            if ((offset >> 16) & 0xffff) {
                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
            }
        } else {
            *ptr++ = movw_immed_u16(reg_d16, offset);
            if (offset & 0x8000)
                *ptr++ = movt_immed_u16(reg_d16, 0xffff);
        }
    }
#endif

    ptr = z3660_bank_skip(ptr);
    switch (size)
    {
        case 4:
#ifdef __aarch64__
            if (offset == 0)
                *ptr++ = str_offset(base, reg, 0);
            else if (offset > -256 && offset < 256)
                *ptr++ = stur_offset(base, reg, offset & 0x1ff);
            else if (offset > 0 && offset < 16384 && (offset & 3) == 0)
                *ptr++ = str_offset(base, reg, offset);
            else {
                if (offset_32bit) {
                    if (offset & 0xffff) {
                        *ptr++ = movw_immed_u16(reg_d16, offset);
                        if ((offset >> 16) & 0xffff) {
                            *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                        }
                    } else {
                        if ((offset >> 16) & 0xffff) {
                            *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                        } else {
                            *ptr++ = mov_reg(reg_d16, 31);
                        }
                    }
                }
                else {
                    if (offset > 0)
                        *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                    else
                        *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                }
                *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                *ptr++ = str_offset(reg_d16, reg, 0);
            }
#else
                if (offset > -4096 && offset < 4096)
                    *ptr++ = str_offset(base, reg, offset);
                else
                    *ptr++ = str_regoffset(base, reg, reg_d16, 0);
#endif
                break;
            case 2:
#ifdef __aarch64__
                if (offset > -256 && offset < 256)
                    *ptr++ = sturh_offset(base, reg, offset & 0x1ff);
                else if (offset >= 0 && offset < 8192 && (offset & 1) == 0)
                    *ptr++ = strh_offset(base, reg, offset);
                else {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                            }
                        }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                    *ptr++ = strh_offset(reg_d16, reg, 0);
                }
#else
                if (offset > -256 && offset < 256)
                    *ptr++ = strh_offset(base, reg, offset);
                else
                    *ptr++ = strh_regoffset(base, reg, reg_d16);
#endif
                break;
            case 1:
#ifdef __aarch64__
                if (offset > -256 && offset < 256)
                    *ptr++ = sturb_offset(base, reg, offset);
                else if (offset >= 0 && offset < 4096)
                    *ptr++ = strb_offset(base, reg, offset);
                else {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                        }
                    }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg_d16, base, reg_d16, LSL, 0);
                    *ptr++ = strb_offset(reg_d16, reg, 0);
                }
#else
                if (offset > -4096 && offset < 4096)
                    *ptr++ = strb_offset(base, reg, offset);
                else
                    *ptr++ = strb_regoffset(base, reg, reg_d16, 0);
#endif
                break;
            case 0:
#ifdef __aarch64__
                if (offset > -4096 && offset < 4096)
                {
                    if (offset < 0)
                        *ptr++ = sub_immed(reg, base, -offset);
                    else
                        *ptr++ = add_immed(reg, base, offset);
                }
                else
                {
                    if (offset_32bit) {
                        if (offset & 0xffff) {
                            *ptr++ = movw_immed_u16(reg_d16, offset);
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = movt_immed_u16(reg_d16, (offset >> 16) & 0xffff);
                            }
                        } else {
                            if ((offset >> 16) & 0xffff) {
                                *ptr++ = mov_immed_u16(reg_d16, (offset >> 16) & 0xffff, 1);
                            } else {
                                *ptr++ = mov_reg(reg_d16, 31);
                            }
                        }
                    } else {
                        if (offset > 0)
                            *ptr++ = mov_immed_u16(reg_d16, offset, 0);
                        else
                            *ptr++ = movn_immed_u16(reg_d16, -offset - 1, 0);
                    }
                    *ptr++ = add_reg(reg, base, reg_d16, LSL, 0);
                }
#else
                *ptr++ = add_reg(reg, base, reg_d16, LSL, 0);
#endif
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
    ptr = emit_aerr_guard_end(ptr);
        RA_FreeARMRegister(&ptr, reg_d16);

    if (free_base)
        RA_FreeARMRegister(&ptr, base);

    return ptr;
}

static inline __attribute__((always_inline)) uint32_t * store_reg_to_addr(uint32_t *ptr, uint8_t size, uint8_t base, uint8_t reg, uint8_t index, uint8_t shift)
{
    int free_base = 0;

    if (base == 0xff)
    {
        free_base = 1;
        base = RA_AllocARMRegister(&ptr);
        *ptr++ = mov_immed_u8(base, 0); /* A32: no zero register - upstream's mov_reg(base, 31) encodes garbage here */
    }

    ptr = emit_aerr_guard(ptr, size, base, index, shift, 0, 1, reg, 1);

    if (index == 0xff)
    {
        switch (size)
        {
            case 4:
                *ptr++ = str_offset(base, reg, 0);
                break;
            case 2:
                *ptr++ = strh_offset(base, reg, 0);
                break;
            case 1:
                *ptr++ = strb_offset(base, reg, 0);
                break;
            case 0:
                *ptr++ = mov_reg(reg, base);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
    }
    else
    {
        uint8_t tmp = 0xff;
#ifdef __aarch64__
        tmp = RA_AllocARMRegister(&ptr);
        switch (size)
        {
            case 4:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = str_offset(tmp, reg, 0);
                break;
            case 2:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = strh_offset(tmp, reg, 0);
                break;
            case 1:
                *ptr++ = add_reg(tmp, base, index, LSL, shift);
                *ptr++ = strb_offset(tmp, reg, 0);
                break;
            case 0:
                *ptr++ = add_reg(reg, base, index, LSL, shift);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
        RA_FreeARMRegister(&ptr, tmp);
#else
        ptr = z3660_bank_skip(ptr);
        switch (size)
        {
            case 4:
                *ptr++ = str_regoffset(base, reg, index, shift);
                break;
            case 2:
                if (shift) {
                    tmp = RA_AllocARMRegister(&ptr);
                    *ptr++ = lsl_immed(tmp, index, shift);
                    *ptr++ = strh_regoffset(base, reg, tmp);
                    RA_FreeARMRegister(&ptr, tmp);
                } else {
                    *ptr++ = strh_regoffset(base, reg, index);
                }
                break;
            case 1:
                *ptr++ = strb_regoffset(base, reg, index, shift);
                break;
            case 0:
                *ptr++ = add_reg(reg, base, index, LSL, shift);
                break;
            default:
                kprintf("Unknown size opcode\n");
                break;
        }
#endif
    }

    ptr = emit_aerr_guard_end(ptr);
    if (free_base)
        RA_FreeARMRegister(&ptr, base);

    return ptr;
}

#define M68K_EA_DA 0x8000
#define M68K_EA_REG 0x7000
#define M68K_EA_WL 0x0800
#define M68K_EA_SCALE 0x0600
#define M68K_EA_FULL 0x0100
#define M68K_EA_OFF8 0x00FF

#define M68K_EA_BS 0x0080
#define M68K_EA_IS 0x0040
#define M68K_EA_BD_SIZE 0x0030
#define M68K_EA_IIS 0x0007

/*
    Emits ARM insns to load effective address and read value from ther to specified register.

    Inputs:
        ptr     pointer to ARM instruction stream
        size    size of data for load operation, can be 4 (long), 2 (short) or 1 (byte).
                If size of 0 is specified the function does not load a value from EA into
                register but rather loads the EA into that register.
                If postincrement or predecrement modes are used and size 0 is specified, then
                the instruction translator is reponsible for increasing/decreasing the address
                register, otherwise it is done in this function!
        arm_reg ARM register to store the EA or value from EA into
        ea      EA encoded field.
        m68k_ptr pointer to m68k instruction stream past the instruction opcode itself. It may
                be increased if further bytes from m68k side are read

    Output:
        ptr     pointer to ARM instruction stream after the newly generated code
*/
uint32_t *EMIT_LoadFromEffectiveAddress(uint32_t *ptr, uint8_t size, uint8_t *arm_reg, uint8_t ea, uint16_t *m68k_ptr, uint8_t *ext_words, uint8_t read_only, int32_t *imm_offset)
{
    uint8_t mode = ea >> 3;
    uint8_t src_reg = ea & 7;

    if (imm_offset)
        *imm_offset = 0;

    if (mode == 0) /* Mode 000: Dn */
    {
        switch (size)
        {
            case 4:
            case 2:
            case 1:
                if (read_only)
                    *arm_reg = RA_MapM68kRegister(&ptr, src_reg);
                else
                    *arm_reg = RA_CopyFromM68kRegister(&ptr, src_reg);
                break;
            case 0:
#ifdef __aarch64__
                kprintf("Load form EA: Dn with wrong operand size! Opcode %04x at %08x\n", BE16(m68k_ptr[-*ext_words]), m68k_ptr - *ext_words);
#else
                *arm_reg = RA_AllocARMRegister(&ptr);
                *ptr++ = add_immed(*arm_reg, REG_CTX, __builtin_offsetof(struct M68KState, D[src_reg]));
#endif
                break;
            default:
                kprintf("Wrong size\n");
                break;
        }
    }
    else if (mode == 1) /* Mode 001: An */
    {
        switch (size)
        {
            case 4:
            case 2:
                if (read_only)
                    *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
                else
                    *arm_reg = RA_CopyFromM68kRegister(&ptr, src_reg + 8);
                break;
            case 0:
#ifdef __aarch64__
                kprintf("Load form EA: An with wrong operand size! Opcode %04x at %08x\n", BE16(m68k_ptr[-*ext_words]), m68k_ptr - *ext_words);
                {
                    uint16_t *ptr = &m68k_ptr[-*ext_words] - 8;
                    for (int i=0; i < 16; i++)
                        kprintf("%04x ", ptr[i]);
                    kprintf("\n");
                }
#else
                *arm_reg = RA_AllocARMRegister(&ptr);
                *ptr++ = add_immed(*arm_reg, REG_CTX, __builtin_offsetof(struct M68KState, A[src_reg]));
#endif
                break;
            default:
                kprintf("Wrong size\n");
                break;
        }
    }
    else
    {
        if (*arm_reg == 0xff)
            *arm_reg = RA_AllocARMRegister(&ptr);

        if (mode == 2) /* Mode 002: (An) */
        {
            if (size == 0) {
                if (read_only) {
                    RA_FreeARMRegister(&ptr, *arm_reg);
                    *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
                } else {
                    uint8_t tmp = RA_MapM68kRegister(&ptr, src_reg + 8);
                    *ptr++ = mov_reg(*arm_reg, tmp);
                }
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                ptr = emit_aerr_guard(ptr, size, reg_An, 0xff, 0, 0, 0, *arm_reg, 0);
                switch (size)
                {
                    case 4:
                        *ptr++ = ldr_offset(reg_An, *arm_reg, 0);
                        break;
                    case 2:
                        *ptr++ = ldrh_offset(reg_An, *arm_reg, 0);
                        break;
                    case 1:
                        *ptr++ = ldrb_offset(reg_An, *arm_reg, 0);
                        break;
                    default:
                        kprintf("Unknown size opcode\n");
                        break;
                }
            }
        }
        else if (mode == 3) /* Mode 003: (An)+ */
        {
            if (size == 0) {
                RA_FreeARMRegister(&ptr, *arm_reg);
                *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);

                RA_SetDirtyM68kRegister(&ptr, 8 + src_reg);
                ptr = emit_aerr_guard(ptr, size, reg_An, 0xff, 0, 0, 0, *arm_reg, 0);

                /* Rare case where source and dest are the same register and size == 4 */
                if (size == 4 && reg_An == *arm_reg) {
                    *ptr++ = ldr_offset(reg_An, *arm_reg, 0);
                }
                else
                {
                    switch (size)
                    {
                        case 4:
                            *ptr++ = ldr_offset_postindex(reg_An, *arm_reg, 4);
                            break;
                        case 2:
                            *ptr++ = ldrh_offset_postindex(reg_An, *arm_reg, 2);
                            break;
                        case 1:
                            if (src_reg == 7)
                                *ptr++ = ldrb_offset_postindex(reg_An, *arm_reg, 2);
                            else
                                *ptr++ = ldrb_offset_postindex(reg_An, *arm_reg, 1);
                            break;
                        default:
                            kprintf("Unknown size opcode\n");
                            break;
                    }
                }
            }
        }
        else if (mode == 4) /* Mode 004: -(An) */
        {
            if (size == 0) {
                RA_FreeARMRegister(&ptr, *arm_reg);
                *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                RA_SetDirtyM68kRegister(&ptr, 8 + src_reg);
                ptr = emit_aerr_guard(ptr, size, reg_An, 0xff, 0, -(int32_t)size, 0, *arm_reg, 0);

                /* Rare case where source and dest are the same register and size == 4 */
                if (size == 4 && reg_An == *arm_reg) {
                    *ptr++ = ldur_offset(reg_An, *arm_reg, -4);
                }
                else
                {
                    switch (size)
                    {
                        case 4:
                            *ptr++ = ldr_offset_preindex(reg_An, *arm_reg, -4);
                            break;
                        case 2:
                            *ptr++ = ldrh_offset_preindex(reg_An, *arm_reg, -2);
                            break;
                        case 1:
                            if (src_reg == 7)
                                *ptr++ = ldrb_offset_preindex(reg_An, *arm_reg, -2);
                            else
                                *ptr++ = ldrb_offset_preindex(reg_An, *arm_reg, -1);
                            break;
                        default:
                            kprintf("Unknown size opcode\n");
                            break;
                    }
                }
            }
        }
        else if (mode == 5) /* Mode 005: (d16, An) */
        {
            if (imm_offset && size == 0 && read_only)
            {
                RA_FreeARMRegister(&ptr, *arm_reg);
                *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
                *imm_offset = (int16_t)BE16(m68k_ptr[(*ext_words)++]);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                int16_t off16 = (int16_t)BE16(m68k_ptr[(*ext_words)++]);

                ptr = load_reg_from_addr_offset(ptr, size, reg_An, *arm_reg, off16, 0);
            }
        }
        else if (mode == 6) /* Mode 006: (d8, An, Xn.SIZE*SCALE) */
        {
            uint16_t brief = BE16(m68k_ptr[(*ext_words)++]);
            uint8_t extra_reg = (brief >> 12) & 7;

            if ((brief & 0x0100) == 0)
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                uint8_t tmp1 = 0xff;
                uint8_t tmp2 = 0xff;
                int8_t displ = brief & 0xff;

                if (displ > 0)
                {
                    tmp1 = RA_AllocARMRegister(&ptr);
                    *ptr++ = add_immed(tmp1, reg_An, displ);
                }
                else if (displ < 0)
                {
                    tmp1 = RA_AllocARMRegister(&ptr);
                    *ptr++ = sub_immed(tmp1, reg_An, -displ);
                }
                else
                {
                    //*ptr++ = mov_reg(tmp1, reg_An);
                }


                if (brief & (1 << 11))
                {
                    if (brief & 0x8000)
                        tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                    else
                        tmp2 = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                }
                else
                {
                    if (brief & 0x8000)
                        tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                    else
                        tmp2 = RA_MapM68kRegister(&ptr, extra_reg);
                    
                    uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                    *ptr++ = sxth(tmp3, tmp2);
#else
                    *ptr++ = sxth(tmp3, tmp2);
#endif
                    RA_FreeARMRegister(&ptr, tmp2);
                    tmp2 = tmp3;
                }

                ptr = load_reg_from_addr(ptr, size, displ ? tmp1 : reg_An, *arm_reg, tmp2, (brief >> 9) & 3);

                if (displ)
                    RA_FreeARMRegister(&ptr, tmp1);

                RA_FreeARMRegister(&ptr, tmp2);
            }
            else
            {
                uint8_t bd_reg = 0xff;
                uint8_t outer_reg = 0xff;
                uint8_t base_reg = 0xff;
                uint8_t index_reg = 0xff;

                /* Check if base register is suppressed */
                if (!(brief & M68K_EA_BS))
                {
                    /* Base register in use. Alloc it and load its contents */
                    base_reg = RA_MapM68kRegister(&ptr, 8 + src_reg);
                }

                /* Check if index register is in use */
                if (!(brief & M68K_EA_IS))
                {
                    /* Index register in use. Alloc it and load its contents */
                    if (brief & (1 << 11))
                    {
                        if (brief & 0x8000)
                            index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                        else
                            index_reg = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                    }
                    else
                    {
                        if (brief & 0x8000)
                            index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                        else
                            index_reg = RA_MapM68kRegister(&ptr, extra_reg);

                        uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                        *ptr++ = sxth(tmp3, index_reg);
#else
                        *ptr++ = sxth(tmp3, index_reg);
#endif
                        RA_FreeARMRegister(&ptr, index_reg);
                        index_reg = tmp3;
                    }
                }

                uint16_t lo16, hi16;

                /* Check if base displacement needs to be fetched */
                switch ((brief & M68K_EA_BD_SIZE) >> 4)
                {
                    case 2: /* Word displacement */
                        bd_reg = RA_AllocARMRegister(&ptr);
                        lo16 = BE16(m68k_ptr[(*ext_words)++]);
                        ptr = load_s16_ext32(ptr, bd_reg, lo16);
                        break;
                    case 3: /* Long displacement */
                        bd_reg = RA_AllocARMRegister(&ptr);
                        hi16 = BE16(m68k_ptr[(*ext_words)++]);
                        lo16 = BE16(m68k_ptr[(*ext_words)++]);
                        *ptr++ = movw_immed_u16(bd_reg, lo16);
                        if (hi16 != 0)
                            *ptr++ = movt_immed_u16(bd_reg, hi16);
                        break;
                }

                /* Check if outer displacement needs to be fetched */
                switch ((brief & M68K_EA_IIS) & 3)
                {
                    case 2: /* Word outer displacement */
                        outer_reg = RA_AllocARMRegister(&ptr);
                        lo16 = BE16(m68k_ptr[(*ext_words)++]);
                        ptr = load_s16_ext32(ptr, outer_reg, lo16);
                        break;
                    case 3: /* Long outer displacement */
                        outer_reg = RA_AllocARMRegister(&ptr);
                        hi16 = BE16(m68k_ptr[(*ext_words)++]);
                        lo16 = BE16(m68k_ptr[(*ext_words)++]);
                        *ptr++ = movw_immed_u16(outer_reg, lo16);
                        if (hi16 != 0)
                            *ptr++ = movt_immed_u16(outer_reg, hi16);
                        break;
                }

                if ((brief & 0x0f) == 0)
                {
                    /* Address register indirect with index mode */
                    if (base_reg != 0xff && bd_reg != 0xff)
                    {
#ifdef __aarch64__
                        *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                        *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                    }
                    else if (bd_reg == 0xff && base_reg != 0xff)
                    {
                        bd_reg = base_reg;
                    }
                    /*
                        Now, either base register or base displacement were given, if
                        index register was specified, use it.
                    */
                    ptr = load_reg_from_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                }
                else
                {
                    if (bd_reg == 0xff)
                    {
                        bd_reg = RA_AllocARMRegister(&ptr);
                        if (base_reg == 0xff)
                            *ptr++ = mov_immed_u8(bd_reg, 0); /* upstream c0f639e: mov_reg(bd_reg, 31) */
                        else
                            *ptr++ = mov_reg(bd_reg, base_reg);
                        base_reg = 0xff;
                    }

                    /* Postindexed mode */
                    if (brief & 0x04)
                    {
                        /* Fetch data from base reg */
                        if (base_reg == 0xff)
                            *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                        else
#ifdef __aarch64__
                            *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
#else
                            *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
#endif
                        if (outer_reg != 0xff)
#ifdef __aarch64__
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif

                        ptr = load_reg_from_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                    }
                    else /* Preindexed mode */
                    {
                        /* Fetch data from base reg with eventually applied index */
                        if (brief & M68K_EA_IS)
                        {
                            if (bd_reg == 0xff) {
                                bd_reg = RA_AllocARMRegister(&ptr);
                                *ptr++ = ldr_offset(base_reg, bd_reg, 0);
                            }
                            else
                                ptr = load_reg_from_addr(ptr, 4, base_reg, bd_reg, bd_reg, 0);
                        }
                        else
                        {
#ifdef __aarch64__
                            if (bd_reg != 0xff && base_reg != 0xff) /* upstream 88b7d9a */
                                *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                            if (bd_reg != 0xff && base_reg != 0xff) /* upstream 88b7d9a */
                                *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                            ptr = load_reg_from_addr(ptr, 4, bd_reg, bd_reg, index_reg, (brief >> 9) & 3);
                        }

                        if (outer_reg != 0xff)
#ifdef __aarch64__
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif
                        ptr = load_reg_from_addr(ptr, size, bd_reg, *arm_reg, 0xff, 0);
                    }
                }

                if (bd_reg != 0xff)
                    RA_FreeARMRegister(&ptr, bd_reg);
                if (outer_reg != 0xff)
                    RA_FreeARMRegister(&ptr, outer_reg);
                if (base_reg != 0xff)
                    RA_FreeARMRegister(&ptr, base_reg);
                if (index_reg != 0xff)
                    RA_FreeARMRegister(&ptr, index_reg);
            }
        }
        else if (mode == 7)
        {
            if (src_reg == 2) /* (d16, PC) mode */
            {
                if (imm_offset && size == 0 && read_only)
                {
                    int8_t off8 = 2 + 2*(*ext_words);
                    ptr = EMIT_GetOffsetPC(ptr, &off8);
                    RA_FreeARMRegister(&ptr, *arm_reg);
                    *arm_reg = REG_PC;
                    *imm_offset = off8 + (int16_t)BE16(m68k_ptr[(*ext_words)++]);
                }
                else
                {
                    int8_t off8 = 2 + 2*(*ext_words);
                    ptr = EMIT_GetOffsetPC(ptr, &off8);
                    int32_t off = off8 + (int16_t)(BE16(m68k_ptr[(*ext_words)++]));

                    ptr = load_reg_from_addr_offset(ptr, size, REG_PC, *arm_reg, off, 1);
                }
            }
            else if (src_reg == 3)
            {
                uint16_t brief = BE16(m68k_ptr[(*ext_words)++]);
                uint8_t extra_reg = (brief >> 12) & 7;

                if ((brief & 0x0100) == 0)
                {
                    uint8_t tmp1 = RA_AllocARMRegister(&ptr);
                    uint8_t tmp2 = 0xff;
                    if (*arm_reg == 0xff)
                        *arm_reg = RA_AllocARMRegister(&ptr);
                    int8_t displ = brief & 0xff;
                    int8_t off = 2 + 2*(*ext_words - 1);
                    int16_t full_off = 0;
                    ptr = EMIT_GetOffsetPC(ptr, &off);

                    full_off = off + displ;

                    if (full_off >= 0)
                    {
                        *ptr++ = add_immed(tmp1, REG_PC, full_off);
                    }
                    else
                    {
                        *ptr++ = sub_immed(tmp1, REG_PC, -full_off);
                    }

                    if (brief & (1 << 11))
                    {
                        if (brief & 0x8000)
                            tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                        else
                            tmp2 = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                    }
                    else
                    {
                        if (brief & 0x8000)
                            tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                        else
                            tmp2 = RA_MapM68kRegister(&ptr, extra_reg);

                        uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                        *ptr++ = sxth(tmp3, tmp2);
#else
                        *ptr++ = sxth(tmp3, tmp2);
#endif
                        RA_FreeARMRegister(&ptr, tmp2);
                        tmp2 = tmp3;
                    }

                    ptr = load_reg_from_addr(ptr, size, tmp1, *arm_reg, tmp2, (brief >> 9) & 3);

                    RA_FreeARMRegister(&ptr, tmp1);
                    RA_FreeARMRegister(&ptr, tmp2);
                }
                else
                {
                    uint8_t bd_reg = 0xff;
                    uint8_t outer_reg = 0xff;
                    uint8_t base_reg = 0xff;
                    uint8_t index_reg = 0xff;

                    /* Check if base register is suppressed */
                    if (!(brief & M68K_EA_BS))
                    {
                        /* Base register in use. Alloc it and load its contents */
                        base_reg = RA_AllocARMRegister(&ptr);
                        int8_t off = 2 + 2*(*ext_words - 1);
                        //ptr = EMIT_FlushPC(ptr);
                        ptr = EMIT_GetOffsetPC(ptr, &off);
                        if (off > 0)
                            *ptr++ = add_immed(base_reg, REG_PC, off);
                        else
                            *ptr++ = sub_immed(base_reg, REG_PC, -off);
                    }

                    /* Check if index register is in use */
                    if (!(brief & M68K_EA_IS))
                    {
                        /* Index register in use. Alloc it and load its contents */
                        if (brief & (1 << 11))
                        {
                            if (brief & 0x8000)
                                index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                            else
                                index_reg = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                        }
                        else
                        {
                            if (brief & 0x8000)
                                index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                            else
                                index_reg = RA_MapM68kRegister(&ptr, extra_reg);

                            uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                            *ptr++ = sxth(tmp3, index_reg);
#else
                            *ptr++ = sxth(tmp3, index_reg);
#endif
                            RA_FreeARMRegister(&ptr, index_reg);
                            index_reg = tmp3;
                        }
                    }

                    int8_t pc_off = 2 + (*ext_words) * 2;
                    ptr = EMIT_GetOffsetPC(ptr, &pc_off);
                    /* Check if base displacement needs to be fetched */
                    switch ((brief & M68K_EA_BD_SIZE) >> 4)
                    {
                        case 2: /* Word displacement */
                            bd_reg = RA_AllocARMRegister(&ptr);
                            *ptr++ = ldrsh_offset(REG_PC, bd_reg, pc_off);
                            (*ext_words)++;
                            break;
                        case 3: /* Long displacement */
                            bd_reg = RA_AllocARMRegister(&ptr);
                            if (pc_off & 2) {
                                *ptr++ = ldur_offset(REG_PC, bd_reg, pc_off);
                            } else {
                                *ptr++ = ldr_offset(REG_PC, bd_reg, pc_off);
                            }
                            (*ext_words) += 2;
                            break;
                    }

                    pc_off = 2 + (*ext_words) * 2;
                    ptr = EMIT_GetOffsetPC(ptr, &pc_off);

                    /* Check if outer displacement needs to be fetched */
                    switch ((brief & M68K_EA_IIS) & 3)
                    {
                        case 2: /* Word outer displacement */
                            outer_reg = RA_AllocARMRegister(&ptr);
                            *ptr++ = ldrsh_offset(REG_PC, outer_reg, pc_off);
                            (*ext_words)++;
                            break;
                        case 3: /* Long outer displacement */
                            outer_reg = RA_AllocARMRegister(&ptr);
                            if (pc_off & 2) {
                                *ptr++ = ldur_offset(REG_PC, outer_reg, pc_off);
                            }
                            else
                                *ptr++ = ldr_offset(REG_PC, outer_reg, pc_off);
                            (*ext_words) += 2;
                            break;
                    }

                    if ((brief & 0x0f) == 0)
                    {
                        /* Address register indirect with index mode */
                        if (base_reg != 0xff && bd_reg != 0xff)
                        {
#ifdef __aarch64__
                            *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                            *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                        }
                        else if (bd_reg == 0xff && base_reg != 0xff)
                        {
                            bd_reg = base_reg;
                        }
                        /*
                            Now, either base register or base displacement were given, if
                            index register was specified, use it.
                        */
                        ptr = load_reg_from_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                    }
                    else
                    {
                        if (bd_reg == 0xff)
                        {
                            bd_reg = RA_AllocARMRegister(&ptr);
                            if (base_reg == 0xff)
                                *ptr++ = mov_immed_u8(bd_reg, 0); /* upstream c0f639e: mov_reg(bd_reg, 31) */
                            else
                                *ptr++ = mov_reg(bd_reg, base_reg);
                            RA_FreeARMRegister(&ptr, base_reg);
                            base_reg = 0xff;
                        }

                        /* Postindexed mode */
                        if (brief & 0x04)
                        {
                            /* Fetch data from base reg */
                            if (base_reg == 0xff)
                                *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                            else
#ifdef __aarch64__
                                *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
                            if (outer_reg != 0xff)
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                                *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
                            if (outer_reg != 0xff)
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif
                            ptr = load_reg_from_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                        }
                        else /* Preindexed mode */
                        {
                            /* Fetch data from base reg with eventually applied index */
                            if (brief & M68K_EA_IS)
                            {
                                if (bd_reg == 0xff) {
                                    bd_reg = RA_AllocARMRegister(&ptr);
                                    *ptr++ = ldr_offset(base_reg, bd_reg, 0);
                                }
                                else
#ifdef __aarch64__
                                {
                                    if (base_reg == 0xff) {
                                        uint8_t t = RA_AllocARMRegister(&ptr);
                                        *ptr++ = mov_reg(t, 31);
                                        *ptr++ = ldr_regoffset(t, bd_reg, bd_reg, UXTW, 0);
                                        RA_FreeARMRegister(&ptr, t);
                                    }
                                    else {
                                        *ptr++ = ldr_regoffset(base_reg, bd_reg, bd_reg, UXTW, 0);
                                    }
                                }
                                    
#else
                                {
                                    /* upstream f3db6b0 class, A32: suppressed base -> plain [bd_reg] load */
                                    if (base_reg == 0xff)
                                        *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                                    else
                                        *ptr++ = ldr_regoffset(base_reg, bd_reg, bd_reg, UXTW, 0);
                                }
#endif
                            }
                            else
                            {
#ifdef __aarch64__
                                if (bd_reg != 0xff && base_reg != 0xff) /* upstream c0f639e */
                                    *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                                if (bd_reg != 0xff && base_reg != 0xff) /* upstream c0f639e */
                                    *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);

#endif
                                ptr = load_reg_from_addr(ptr, 4, bd_reg, bd_reg, index_reg, (brief >> 9) & 3);
                            }

                            if (outer_reg != 0xff)
#ifdef __aarch64__
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif
                            ptr = load_reg_from_addr_offset(ptr, size, bd_reg, *arm_reg, 0, 0);
                        }
                    }

                    if (bd_reg != 0xff)
                        RA_FreeARMRegister(&ptr, bd_reg);
                    if (outer_reg != 0xff)
                        RA_FreeARMRegister(&ptr, outer_reg);
                    if (base_reg != 0xff)
                        RA_FreeARMRegister(&ptr, base_reg);
                    if (index_reg != 0xff)
                        RA_FreeARMRegister(&ptr, index_reg);
                }
            }
            else if (src_reg == 0)
            {
                uint16_t lo16;
                lo16 = BE16(m68k_ptr[(*ext_words)++]);

                if (size == 0) {
                    ptr = load_s16_ext32(ptr, *arm_reg, lo16);
                }
                else
                {
                    uint8_t tmp_reg = RA_AllocARMRegister(&ptr);
                    ptr = load_s16_ext32(ptr, tmp_reg, lo16);
                    ptr = load_reg_from_addr_offset(ptr, size, tmp_reg, *arm_reg, 0, 0);
                    RA_FreeARMRegister(&ptr, tmp_reg);
                }
            }
            else if (src_reg == 1)
            {
                uint16_t hi16, lo16;
                hi16 = BE16(m68k_ptr[(*ext_words)++]);
                lo16 = BE16(m68k_ptr[(*ext_words)++]);

                if (size == 0) {
#ifdef __aarch64__
                    if (lo16 == 0 && hi16 == 0)
                    {
                        *ptr++ = mov_reg(*arm_reg, 31);
                    }
                    else if (lo16 != 0)
                    {
                        *ptr++ = movw_immed_u16(*arm_reg, lo16);
                        if (hi16 != 0 || lo16 & 0x8000)
                            *ptr++ = movt_immed_u16(*arm_reg, hi16);
                    }
                    else
                    {
                        *ptr++ = mov_immed_u16(*arm_reg, hi16, 1);
                    }
#else
                    *ptr++ = movw_immed_u16(*arm_reg, lo16);
                    if (hi16 != 0 || lo16 & 0x8000)
                        *ptr++ = movt_immed_u16(*arm_reg, hi16);
#endif
                }
#if defined(EMU68_BANK_FASTPATH) && !defined(__aarch64__)
                else if (amiga_is_fixed_bank_addr(((uint32_t)hi16 << 16) | lo16)
                         && bank_reg_ok(*arm_reg))
                {
                    ptr = emit_aerr_static(ptr, size, ((uint32_t)hi16 << 16) | lo16, 0);
                    ptr = emit_bank_load(ptr, size, ((uint32_t)hi16 << 16) | lo16, *arm_reg);
                }
#endif
#if defined(Z3660_JIT_BANK_RTG)
                #if defined(Z3660_BANK_STATIC_GATE)
                else if (z3660_reg_is_bank(((uint32_t)hi16 << 16) | lo16)
                         && bank_reg_ok(*arm_reg)
                         && (size == 1 || size == 2 || size == 4))
                {
                    /* The gate call IS the access: nothing here can fault.
                       OFF by default: the gate pushes onto the guest's stack (sp IS the m68k A7 in
                       this port) and a full boot never exercises it - the log carries no [JIT:GATE]
                       line at all, because the Kickstart learns the RTG base from autoconfig and
                       never emits an absolute access to the window. Every access goes through the
                       run-time table instead. Keeping the push/pop in the stream for a path that is
                       never taken only adds a way to move A7. */
                    ptr = z3660_bank_static(ptr, size, ((uint32_t)hi16 << 16) | lo16, *arm_reg, 0);
                }
                #endif
#endif
                else
                {
                    uint8_t tmp_reg = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                    if (lo16 == 0 && hi16 == 0)
                    {
                        *ptr++ = mov_reg(tmp_reg, 31);
                    }
                    else if (lo16 != 0)
                    {
                        *ptr++ = movw_immed_u16(tmp_reg, lo16);
                        if (hi16 != 0 || lo16 & 0x8000)
                            *ptr++ = movt_immed_u16(tmp_reg, hi16);
                    }
                    else
                    {
                        *ptr++ = mov_immed_u16(tmp_reg, hi16, 1);
                    }
#else
                    *ptr++ = movw_immed_u16(tmp_reg, lo16);
                    if (hi16 != 0 || lo16 & 0x8000)
                        *ptr++ = movt_immed_u16(tmp_reg, hi16);
#endif
                    /* absolute long: the address is a translate-time constant */
                    ptr = emit_aerr_static(ptr, size, ((uint32_t)hi16 << 16) | lo16, 0);
                    switch (size)
                    {
                        case 4:
                            *ptr++ = ldr_offset(tmp_reg, *arm_reg, 0);
                            break;
                        case 2:
                            *ptr++ = ldrh_offset(tmp_reg, *arm_reg, 0);
                            break;
                        case 1:
                            *ptr++ = ldrb_offset(tmp_reg, *arm_reg, 0);
                            break;
                    }
                    RA_FreeARMRegister(&ptr, tmp_reg);
                }
            }
            else if (src_reg == 4)
            {
                int8_t pc_off;
                uint16_t lo16, hi16, off;
                switch (size)
                {
                    case 4:
                        hi16 = BE16(m68k_ptr[(*ext_words)++]);
                        lo16 = BE16(m68k_ptr[(*ext_words)++]);
#ifdef __aarch64__
                        if (lo16 == 0 && hi16 == 0)
                        {
                            *ptr++ = mov_reg(*arm_reg, 31);
                        }
                        else if (lo16 != 0)
                        {
                            *ptr++ = movw_immed_u16(*arm_reg, lo16);
                            if (hi16 != 0 || lo16 & 0x8000)
                                *ptr++ = movt_immed_u16(*arm_reg, hi16);
                        }
                        else
                        {
                            *ptr++ = mov_immed_u16(*arm_reg, hi16, 1);
                        }
#else
                        *ptr++ = movw_immed_u16(*arm_reg, lo16);
                        if (hi16 != 0)
                            *ptr++ = movt_immed_u16(*arm_reg, hi16);
#endif
                        break;
                    case 2:
                        off = BE16(m68k_ptr[(*ext_words)++]);
                        *ptr++ = movw_immed_u16(*arm_reg, off);
                        break;
                    case 1:
                        off = BE16(m68k_ptr[(*ext_words)++]);
                        *ptr++ = mov_immed_u8(*arm_reg, off);
                        break;
                    case 0:
                        pc_off = 2 + 2*(*ext_words);
                        ptr = EMIT_GetOffsetPC(ptr, &pc_off);
                        *ptr++ = add_immed(*arm_reg, REG_PC, pc_off);
                        break;
                }
            }
        }
    }

    return ptr;
}

/*
    Emits ARM insns to load effective address and store value from specified register to the EA.

    Inputs:
        ptr     pointer to ARM instruction stream
        size    size of data for store operation, can be 4 (long), 2 (short) or 1 (byte).
                If size of 0 is specified the function does not store a value from register into
                EA but rather loads the EA into that register.
                If postincrement or predecrement modes are used and size 0 is specified, then
                the instruction translator is reponsible for increasing/decreasing the address
                register, otherwise it is done in this function!
        arm_reg ARM register to store the EA or value from EA into
        ea      EA encoded field.
        m68k_ptr pointer to m68k instruction stream past the instruction opcode itself. It may
                be increased if further bytes from m68k side are read

    Output:
        ptr     pointer to ARM instruction stream after the newly generated code
*/

uint32_t *EMIT_StoreToEffectiveAddress(uint32_t *ptr, uint8_t size, uint8_t *arm_reg, uint8_t ea, uint16_t *m68k_ptr, uint8_t *ext_words)
{
    uint8_t mode = ea >> 3;
    uint8_t src_reg = ea & 7;
    (void)ext_words;
    (void)m68k_ptr;
    if (size == 0)
        *arm_reg = RA_AllocARMRegister(&ptr);


    if (mode == 0) /* Mode 000: Dn */
    {
        uint8_t reg_dest;
        switch (size)
        {
            case 4:
#ifdef __aarch64__
                reg_dest = RA_MapM68kRegisterForWrite(&ptr, src_reg);
                *ptr++ = mov_reg(reg_dest, *arm_reg);
#else
                if (RA_IsARMRegisterMapped(*arm_reg)) {
                    reg_dest = RA_MapM68kRegisterForWrite(&ptr, src_reg);
                    *ptr++ = mov_reg(reg_dest, *arm_reg);
                }
                else
                {
                    RA_AssignM68kRegister(&ptr, src_reg, *arm_reg);
                }
#endif
                break;
            case 2:
                reg_dest = RA_MapM68kRegister(&ptr, src_reg);
                RA_SetDirtyM68kRegister(&ptr, src_reg);
                *ptr++ = bfi(reg_dest, *arm_reg, 0, 16);
                break;
            case 1:
                reg_dest = RA_MapM68kRegister(&ptr, src_reg);
                RA_SetDirtyM68kRegister(&ptr, src_reg);
                *ptr++ = bfi(reg_dest, *arm_reg, 0, 8);
                break;
            case 0:
#ifdef __aarch64__
                kprintf("Store to EA with wrong operand size 0\n");
#else
                *ptr++ = add_immed(*arm_reg, REG_CTX, __builtin_offsetof(struct M68KState, D[src_reg]));
#endif
                break;
            default:
                kprintf("Wrong size\n");
                break;
        }
    }
    else if (mode == 1) /* Mode 001: An */
    {
        uint8_t reg_dest;
        switch (size)
        {
            case 4:
#ifdef __aarch64__
                reg_dest = RA_MapM68kRegisterForWrite(&ptr, 8 + src_reg);
                *ptr++ = mov_reg(reg_dest, *arm_reg);
#else
                if (RA_IsARMRegisterMapped(*arm_reg)) {
                    reg_dest = RA_MapM68kRegisterForWrite(&ptr, 8 + src_reg);
                    *ptr++ = mov_reg(reg_dest, *arm_reg);
                }
                else
                {
                    RA_AssignM68kRegister(&ptr, 8 + src_reg, *arm_reg);
                }
#endif
                break;
            case 2:
                reg_dest = RA_MapM68kRegister(&ptr, 8 + src_reg);
                RA_SetDirtyM68kRegister(&ptr, src_reg + 8);
                *ptr++ = bfi(reg_dest, *arm_reg, 0, 16);
                break;
                ;
            case 0:
#ifdef __aarch64__
                kprintf("Store to EA with wrong operand size 0\n");
#else
                *ptr++ = add_immed(*arm_reg, REG_CTX, __builtin_offsetof(struct M68KState, A[src_reg]));
#endif
                break;
            default:
                kprintf("Wrong size\n");
                break;
        }
    }
    else
    {
        if (mode == 2) /* Mode 002: (An) */
        {
            if (size == 0) {
                uint8_t tmp = RA_MapM68kRegister(&ptr, src_reg + 8);
                *ptr++ = mov_reg(*arm_reg, tmp);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                ptr = store_reg_to_addr_offset(ptr, size, reg_An, *arm_reg, 0, 0);
            }
        }
        else if (mode == 3) /* Mode 003: (An)+ */
        {
            if (size == 0) {
                RA_FreeARMRegister(&ptr, *arm_reg);
                *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);

                RA_SetDirtyM68kRegister(&ptr, 8 + src_reg);
                ptr = emit_aerr_guard(ptr, size, reg_An, 0xff, 0, 0, 1, *arm_reg, 0);

                switch (size)
                {
                case 4:
                    *ptr++ = str_offset_postindex(reg_An, *arm_reg, 4);
                    break;
                case 2:
                    *ptr++ = strh_offset_postindex(reg_An, *arm_reg, 2);
                    break;
                case 1:
                    if (src_reg == 7)
                        *ptr++ = strb_offset_postindex(reg_An, *arm_reg, 2);
                    else
                        *ptr++ = strb_offset_postindex(reg_An, *arm_reg, 1);
                    break;
                default:
                    kprintf("Unknown size opcode\n");
                    break;
                }
            }
        }
        else if (mode == 4) /* Mode 004: -(An) */
        {
            if (size == 0) {
                RA_FreeARMRegister(&ptr, *arm_reg);
                *arm_reg = RA_MapM68kRegister(&ptr, src_reg + 8);
            }
            else
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);

                RA_SetDirtyM68kRegister(&ptr, 8 + src_reg);
                ptr = emit_aerr_guard(ptr, size, reg_An, 0xff, 0, -(int32_t)size, 1, *arm_reg, 0);

                switch (size)
                {
                case 4:
                    *ptr++ = str_offset_preindex(reg_An, *arm_reg, -4);
                    break;
                case 2:
                    *ptr++ = strh_offset_preindex(reg_An, *arm_reg, -2);
                    break;
                case 1:
                    if (src_reg == 7)
                        *ptr++ = strb_offset_preindex(reg_An, *arm_reg, -2);
                    else
                        *ptr++ = strb_offset_preindex(reg_An, *arm_reg, -1);
                    break;
                default:
                    kprintf("Unknown size opcode\n");
                    break;
                }
            }
        }
        else if (mode == 5) /* Mode 005: (d16, An) */
        {
            uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
            int16_t off16 = (int16_t)BE16(m68k_ptr[(*ext_words)++]);

            ptr = store_reg_to_addr_offset(ptr, size, reg_An, *arm_reg, off16, 0);
        }
        else if (mode == 6) /* Mode 006: (d8, An, Xn.SIZE*SCALE) */
        {
            uint16_t brief = BE16(m68k_ptr[(*ext_words)++]);
            uint8_t extra_reg = (brief >> 12) & 7;

            if ((brief & 0x0100) == 0)
            {
                uint8_t reg_An = RA_MapM68kRegister(&ptr, src_reg + 8);
                uint8_t tmp1 = 0xff;
                uint8_t tmp2 = 0xff;
                int8_t displ = brief & 0xff;

                if (displ > 0)
                {
                    tmp1 = RA_AllocARMRegister(&ptr);
                    *ptr++ = add_immed(tmp1, reg_An, displ);
                }
                else if (displ < 0)
                {
                    tmp1 = RA_AllocARMRegister(&ptr);
                    *ptr++ = sub_immed(tmp1, reg_An, -displ);
                }

                if (brief & (1 << 11))
                {
                    if (brief & 0x8000)
                        tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                    else
                        tmp2 = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                }
                else
                {
                    if (brief & 0x8000)
                        tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                    else
                        tmp2 = RA_MapM68kRegister(&ptr, extra_reg);

                    uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                    *ptr++ = sxth(tmp3, tmp2);
#else
                    *ptr++ = sxth(tmp3, tmp2);
#endif
                    RA_FreeARMRegister(&ptr, tmp2);
                    tmp2 = tmp3;
                }

                ptr = store_reg_to_addr(ptr, size, displ ? tmp1 : reg_An, *arm_reg, tmp2, (brief >> 9) & 3);

                if (displ) RA_FreeARMRegister(&ptr, tmp1);
                RA_FreeARMRegister(&ptr, tmp2);
            }
            else
            {
                uint8_t bd_reg = 0xff;
                uint8_t outer_reg = 0xff;
                uint8_t base_reg = 0xff;
                uint8_t index_reg = 0xff;

                /* Check if base register is suppressed */
                if (!(brief & M68K_EA_BS))
                {
                    /* Base register in use. Alloc it and load its contents */
                    base_reg = RA_MapM68kRegister(&ptr, 8 + src_reg);
                }

                /* Check if index register is in use */
                if (!(brief & M68K_EA_IS))
                {
                    /* Index register in use. Alloc it and load its contents */
                    if (brief & (1 << 11))
                    {
                        if (brief & 0x8000)
                            index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                        else
                            index_reg = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                    }
                    else
                    {
                        if (brief & 0x8000)
                            index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                        else
                            index_reg = RA_MapM68kRegister(&ptr, extra_reg);

                        uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                        *ptr++ = sxth(tmp3, index_reg);
#else
                        *ptr++ = sxth(tmp3, index_reg);
#endif
                        RA_FreeARMRegister(&ptr, index_reg);
                        index_reg = tmp3;
                    }
                }
                uint16_t lo16, hi16;

                /* Check if base displacement needs to be fetched */
                switch ((brief & M68K_EA_BD_SIZE) >> 4)
                {
                case 2: /* Word displacement */
                    bd_reg = RA_AllocARMRegister(&ptr);
                    lo16 = BE16(m68k_ptr[(*ext_words)++]);
                    ptr = load_s16_ext32(ptr, bd_reg, lo16);
                    break;
                case 3: /* Long displacement */
                    bd_reg = RA_AllocARMRegister(&ptr);
                    hi16 = BE16(m68k_ptr[(*ext_words)++]);
                    lo16 = BE16(m68k_ptr[(*ext_words)++]);
                    *ptr++ = movw_immed_u16(bd_reg, lo16);
                    if (hi16)
                        *ptr++ = movt_immed_u16(bd_reg, hi16);
                    break;
                }

                /* Check if outer displacement needs to be fetched */
                switch ((brief & M68K_EA_IIS) & 3)
                {
                case 2: /* Word outer displacement */
                    outer_reg = RA_AllocARMRegister(&ptr);
                    lo16 = BE16(m68k_ptr[(*ext_words)++]);
                    ptr = load_s16_ext32(ptr, outer_reg, lo16);
                    break;
                case 3: /* Long outer displacement */
                    outer_reg = RA_AllocARMRegister(&ptr);
                    hi16 = BE16(m68k_ptr[(*ext_words)++]);
                    lo16 = BE16(m68k_ptr[(*ext_words)++]);
                    *ptr++ = movw_immed_u16(outer_reg, lo16);
                    if (hi16)
                        *ptr++ = movt_immed_u16(outer_reg, hi16);
                    break;
                }

                if ((brief & 0x0f) == 0)
                {
                    /* Address register indirect with index mode */
                    if (base_reg != 0xff && bd_reg != 0xff)
                    {
#ifdef __aarch64__
                        *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                        *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                    }
                    else if (bd_reg == 0xff && base_reg != 0xff)
                    {
                        bd_reg = base_reg;
                    }
                    /*
                        Now, either base register or base displacement were given, if
                        index register was specified, use it.
                    */

                    ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                }
                else
                {
                    if (bd_reg == 0xff)
                    {
                        bd_reg = RA_AllocARMRegister(&ptr);
                        if (base_reg == 0xff)
                            *ptr++ = mov_immed_u8(bd_reg, 0); /* upstream c0f639e: mov_reg(bd_reg, 31) */
                        else
                            *ptr++ = mov_reg(bd_reg, base_reg);
                        base_reg = 0xff;
                    }

                    /* Postindexed mode */
                    if (brief & 0x04)
                    {
                        /* Fetch data from base reg */
                        if (base_reg == 0xff)
                            *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                        else
#ifdef __aarch64__
                            *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
                        if (outer_reg != 0xff)
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                            *ptr++ = ldr_regoffset(bd_reg, bd_reg, base_reg, UXTW, 0);
                        if (outer_reg != 0xff)
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif
                        ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                    }
                    else /* Preindexed mode */
                    {
                        /* Fetch data from base reg with eventually applied index */
                        if (brief & M68K_EA_IS)
                        {
                            if (bd_reg == 0xff)
                            {
                                bd_reg = RA_AllocARMRegister(&ptr);
                                *ptr++ = ldr_offset(base_reg, bd_reg, 0);
                            }
                            else
#ifdef __aarch64__
                            {
                                if (base_reg == 0xff) {
                                    uint8_t t = RA_AllocARMRegister(&ptr);
                                    *ptr++ = mov_reg(t, 31);
                                    *ptr++ = ldr_regoffset(t, bd_reg, bd_reg, UXTW, 0);
                                    RA_FreeARMRegister(&ptr, t);
                                }
                                else
                                    *ptr++ = ldr_regoffset(base_reg, bd_reg, bd_reg, UXTW, 0);
                            }
#else
                            {
                                /* upstream f3db6b0, A32: suppressed base -> plain [bd_reg] load */
                                if (base_reg == 0xff)
                                    *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                                else
                                    *ptr++ = ldr_regoffset(base_reg, bd_reg, bd_reg, UXTW, 0);
                            }
#endif
                        }
                        else
                        {
                            if (bd_reg != 0xff && base_reg != 0xff) /* upstream f3db6b0 */
#ifdef __aarch64__
                                *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                                *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                            ptr = load_reg_from_addr(ptr, 4, bd_reg, bd_reg, index_reg, (brief >> 9) & 3);
                        }

                        if (outer_reg != 0xff)
#ifdef __aarch64__
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                            *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif

                        ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, 0xff, 0);
                    }
                }

                if (bd_reg != 0xff)
                    RA_FreeARMRegister(&ptr, bd_reg);
                if (outer_reg != 0xff)
                    RA_FreeARMRegister(&ptr, outer_reg);
                if (base_reg != 0xff)
                    RA_FreeARMRegister(&ptr, base_reg);
                if (index_reg != 0xff)
                    RA_FreeARMRegister(&ptr, index_reg);
            }
        }
        else if (mode == 7)
        {
            if (src_reg == 2) /* (d16, PC) mode */
            {
                int8_t off = 2;
                int32_t off32 = (int16_t)BE16(m68k_ptr[(*ext_words)++]);
                ptr = EMIT_GetOffsetPC(ptr, &off);
                off32 += off;

                ptr = store_reg_to_addr_offset(ptr, size, REG_PC, *arm_reg, off32, 1);
            }
            else if (src_reg == 3)
            {
                uint16_t brief = BE16(m68k_ptr[(*ext_words)++]);
                uint8_t extra_reg = (brief >> 12) & 7;

                if ((brief & 0x0100) == 0)
                {
                    uint8_t tmp1 = RA_AllocARMRegister(&ptr);
                    uint8_t tmp2 = 0xff;
                    int8_t displ = brief & 0xff;
                    int8_t off = 2;
                    int16_t full_off = 0;
                    ptr = EMIT_GetOffsetPC(ptr, &off);

                    full_off = off + displ;

                    if (full_off >= 0)
                    {
                        *ptr++ = add_immed(tmp1, REG_PC, full_off);
                    }
                    else
                    {
                        *ptr++ = sub_immed(tmp1, REG_PC, -full_off);
                    }

                    if (brief & (1 << 11))
                    {
                        if (brief & 0x8000)
                            tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                        else
                            tmp2 = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                    }
                    else
                    {
                        if (brief & 0x8000)
                            tmp2 = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                        else
                            tmp2 = RA_MapM68kRegister(&ptr, extra_reg);

                        uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                        *ptr++ = sxth(tmp3, tmp2);
#else
                        *ptr++ = sxth(tmp3, tmp2);
#endif
                        RA_FreeARMRegister(&ptr, tmp2);
                        tmp2 = tmp3;
                    }

                    ptr = store_reg_to_addr(ptr, size, tmp1, *arm_reg, tmp2, (brief >> 9) & 3);

                    RA_FreeARMRegister(&ptr, tmp1);
                    RA_FreeARMRegister(&ptr, tmp2);
                }
                else
                {
                    uint8_t bd_reg = 0xff;
                    uint8_t outer_reg = 0xff;
                    uint8_t base_reg = 0xff;
                    uint8_t index_reg = 0xff;

                    /* Check if base register is suppressed */
                    if (!(brief & M68K_EA_BS))
                    {
                        /* Base register in use. Alloc it and load its contents */
                        base_reg = RA_AllocARMRegister(&ptr);
                        int8_t off = 2;
                        //ptr = EMIT_FlushPC(ptr);
                        ptr = EMIT_GetOffsetPC(ptr, &off);
                        if (off > 0)
                            *ptr++ = add_immed(base_reg, REG_PC, off);
                        else
                            *ptr++ = sub_immed(base_reg, REG_PC, -off);

                        //*ptr++ = add_immed(base_reg, REG_PC, 2);
                    }

                    /* Check if index register is in use */
                    if (!(brief & M68K_EA_IS))
                    {
                        /* Index register in use. Alloc it and load its contents */
                        if (brief & (1 << 11))
                        {
                            if (brief & 0x8000)
                                index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg); // RA_CopyFromM68kRegister(&ptr, 8 + extra_reg);
                            else
                                index_reg = RA_MapM68kRegister(&ptr, extra_reg); // RA_CopyFromM68kRegister(&ptr, extra_reg);
                        }
                        else
                        {
                            if (brief & 0x8000)
                                index_reg = RA_MapM68kRegister(&ptr, 8 + extra_reg);
                            else
                                index_reg = RA_MapM68kRegister(&ptr, extra_reg);

                            uint8_t tmp3 = RA_AllocARMRegister(&ptr);
#ifdef __aarch64__
                            *ptr++ = sxth(tmp3, index_reg);
#else
                            *ptr++ = sxth(tmp3, index_reg);
#endif
                            RA_FreeARMRegister(&ptr, index_reg);
                            index_reg = tmp3;
                        }
                    }

                    uint16_t lo16, hi16;

                    /* Check if base displacement needs to be fetched */
                    switch ((brief & M68K_EA_BD_SIZE) >> 4)
                    {
                        case 2: /* Word displacement */
                            bd_reg = RA_AllocARMRegister(&ptr);
                            lo16 = BE16(m68k_ptr[(*ext_words)++]);
                            ptr = load_s16_ext32(ptr, bd_reg, lo16);
                            break;
                        case 3: /* Long displacement */
                            bd_reg = RA_AllocARMRegister(&ptr);
                            hi16 = BE16(m68k_ptr[(*ext_words)++]);
                            lo16 = BE16(m68k_ptr[(*ext_words)++]);
                            *ptr++ = movw_immed_u16(bd_reg, lo16);
                            if (hi16)
                                *ptr++ = movt_immed_u16(bd_reg, hi16);
                            break;
                    }

                    /* Check if outer displacement needs to be fetched */
                    switch ((brief & M68K_EA_IIS) & 3)
                    {
                        case 2: /* Word outer displacement */
                            outer_reg = RA_AllocARMRegister(&ptr);
                            lo16 = BE16(m68k_ptr[(*ext_words)++]);
                            ptr = load_s16_ext32(ptr, outer_reg, lo16);
                            break;
                        case 3: /* Long outer displacement */
                            outer_reg = RA_AllocARMRegister(&ptr);
                            hi16 = BE16(m68k_ptr[(*ext_words)++]);
                            lo16 = BE16(m68k_ptr[(*ext_words)++]);
                            *ptr++ = movw_immed_u16(outer_reg, lo16);
                            if (hi16)
                                *ptr++ = movt_immed_u16(outer_reg, hi16);
                            break;
                    }

                    if ((brief & 0x0f) == 0)
                    {
                        /* Address register indirect with index mode */
                        if (base_reg != 0xff && bd_reg != 0xff)
                        {
#ifdef __aarch64__
                            *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                            *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                        }
                        else if (bd_reg == 0xff && base_reg != 0xff)
                        {
                            bd_reg = base_reg;
                        }
                        /*
                            Now, either base register or base displacement were given, if
                            index register was specified, use it.
                        */
                        ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                    }
                    else
                    {
                        if (bd_reg == 0xff)
                        {
                            bd_reg = RA_AllocARMRegister(&ptr);
                            if (base_reg == 0xff)
                                *ptr++ = mov_immed_u8(bd_reg, 0); /* upstream c0f639e: mov_reg(bd_reg, 31) */
                            else
                                *ptr++ = mov_reg(bd_reg, base_reg);
                            base_reg = 0xff;
                        }

                        /* Postindexed mode */
                        if (brief & 0x04)
                        {
                            /* Fetch data from base reg */
                            if (base_reg == 0xff)
                                *ptr++ = ldr_offset(bd_reg, bd_reg, 0);
                            else
                                ptr = load_reg_from_addr(ptr, 4, bd_reg, bd_reg, base_reg, 0);

                            if (outer_reg != 0xff)
#ifdef __aarch64__
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif

                            ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, index_reg, (brief >> 9) & 3);
                        }
                        else /* Preindexed mode */
                        {
                            /* Fetch data from base reg with eventually applied index */
                            if (brief & M68K_EA_IS)
                            {
                                if (bd_reg == 0xff) {
                                    bd_reg = RA_AllocARMRegister(&ptr);
                                    *ptr++ = ldr_offset(base_reg, bd_reg, 0);
                                }
                                else
                                    ptr = load_reg_from_addr(ptr, 4, base_reg, bd_reg, bd_reg, 0);
                            }
                            else
                            {
                                if (bd_reg != 0xff && base_reg != 0xff) /* upstream 88b7d9a class */
#ifdef __aarch64__
                                    *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#else
                                    *ptr++ = add_reg(bd_reg, base_reg, bd_reg, LSL, 0);
#endif
                                ptr = load_reg_from_addr(ptr, 4, bd_reg, bd_reg, index_reg, (brief >> 9) & 3);
                            }

                            if (outer_reg != 0xff)
#ifdef __aarch64__
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#else
                                *ptr++ = add_reg(bd_reg, bd_reg, outer_reg, LSL, 0);
#endif
                            ptr = store_reg_to_addr(ptr, size, bd_reg, *arm_reg, 0xff, 0);
                        }
                    }

                    if (bd_reg != 0xff)
                        RA_FreeARMRegister(&ptr, bd_reg);
                    if (outer_reg != 0xff)
                        RA_FreeARMRegister(&ptr, outer_reg);
                    if (base_reg != 0xff)
                        RA_FreeARMRegister(&ptr, base_reg);
                    if (index_reg != 0xff)
                        RA_FreeARMRegister(&ptr, index_reg);
                }
            }
            else if (src_reg == 0)
            {
                uint16_t lo16;
                lo16 = BE16(m68k_ptr[(*ext_words)++]);

                if (size == 0) {
                    ptr = load_s16_ext32(ptr, *arm_reg, lo16);
                }
                else
                {
                    uint8_t tmp_reg = RA_AllocARMRegister(&ptr);
                    ptr = load_s16_ext32(ptr, tmp_reg, lo16);
                    ptr = store_reg_to_addr(ptr, size, tmp_reg, *arm_reg, 0xff, 0);
                    RA_FreeARMRegister(&ptr, tmp_reg);
                }
            }
            else if (src_reg == 1)
            {
                uint16_t lo16, hi16;
                hi16 = BE16(m68k_ptr[(*ext_words)++]);
                lo16 = BE16(m68k_ptr[(*ext_words)++]);

                if (size == 0) {
#ifdef __aarch64__
                    if (lo16 == 0 && hi16 == 0)
                    {
                        *ptr++ = mov_reg(*arm_reg, 31);
                    }
                    else if (lo16 != 0)
                    {
                        *ptr++ = movw_immed_u16(*arm_reg, lo16);
                        if (hi16 != 0 || lo16 & 0x8000)
                            *ptr++ = movt_immed_u16(*arm_reg, hi16);
                    }
                    else
                    {
                        *ptr++ = mov_immed_u16(*arm_reg, hi16, 1);
                    }
#else
                    *ptr++ = movw_immed_u16(*arm_reg, lo16);
                    if (hi16 != 0 || lo16 & 0x8000)
                        *ptr++ = movt_immed_u16(*arm_reg, hi16);
#endif
                //    *ptr++ = ldr_offset(REG_PC, *arm_reg, pc_off);
                }
#if defined(EMU68_BANK_FASTPATH) && !defined(__aarch64__)
                else if (amiga_is_fixed_bank_addr(((uint32_t)hi16 << 16) | lo16)
                         && bank_reg_ok(*arm_reg))
                {
                    ptr = emit_aerr_static(ptr, size, ((uint32_t)hi16 << 16) | lo16, 1);
                    ptr = emit_bank_store(ptr, size, ((uint32_t)hi16 << 16) | lo16, *arm_reg);
                }
#endif
#if defined(Z3660_JIT_BANK_RTG)
                #if defined(Z3660_BANK_STATIC_GATE)
                else if (z3660_reg_is_bank(((uint32_t)hi16 << 16) | lo16)
                         && bank_reg_ok(*arm_reg)
                         && (size == 1 || size == 2 || size == 4))
                {
                    /* Same as the load: the gate call replaces the store, nothing faults.
                       OFF by default, see the load site for why. */
                    ptr = z3660_bank_static(ptr, size, ((uint32_t)hi16 << 16) | lo16, *arm_reg, 1);
                }
                #endif
#endif
                else
                {
                    uint8_t tmp_reg = RA_AllocARMRegister(&ptr);
                    //*ptr++ = ldr_offset(REG_PC, tmp_reg, pc_off);
#ifdef __aarch64__
                    if (lo16 == 0 && hi16 == 0)
                    {
                        *ptr++ = mov_reg(tmp_reg, 31);
                    }
                    else if (lo16 != 0)
                    {
                        *ptr++ = movw_immed_u16(tmp_reg, lo16);
                        if (hi16 != 0 || lo16 & 0x8000)
                            *ptr++ = movt_immed_u16(tmp_reg, hi16);
                    }
                    else
                    {
                        *ptr++ = mov_immed_u16(tmp_reg, hi16, 1);
                    }
#else
                    *ptr++ = movw_immed_u16(tmp_reg, lo16);
                    if (hi16 != 0 || lo16 & 0x8000)
                        *ptr++ = movt_immed_u16(tmp_reg, hi16);
#endif
                    ptr = store_reg_to_addr(ptr, size, tmp_reg, *arm_reg, 0xff, 0);

                    RA_FreeARMRegister(&ptr, tmp_reg);
                }
            }
        }
    }

    return ptr;
}
