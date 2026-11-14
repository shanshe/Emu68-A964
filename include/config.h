/*
    Copyright © 2019 Michal Schulz <michal.schulz@gmx.de>
    https://github.com/michalsc

    This Source Code Form is subject to the terms of the
    Mozilla Public License, v. 2.0. If a copy of the MPL was not distributed
    with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
*/

#ifndef _CONFIG_H
#define _CONFIG_H

#define ARM_FEATURE_HAS_DIV     1
#define ARM_FEATURE_HAS_BITFLD  1
#define ARM_FEATURE_HAS_BITCNT  1
#define ARM_FEATURE_HAS_SWP     1
#define ARM_FEATURE_HAS_VDIV    1
#define ARM_FEATURE_HAS_SQRT    1

#ifndef SET_FEATURES_AT_RUNTIME
#define SET_FEATURES_AT_RUNTIME 1
#endif

#ifndef SET_OPTIONS_AT_RUNTIME
#define SET_OPTIONS_AT_RUNTIME  1
#endif

#define EMU68_ARM_CACHE_SIZE    (4*1024*1024)
#ifndef EMU68_M68K_INSN_DEPTH
#define EMU68_M68K_INSN_DEPTH   256
#endif
#ifndef EMU68_CCR_BREAK_AT_UNIT_END
#define EMU68_CCR_BREAK_AT_UNIT_END 1
#endif
#ifndef EMU68_CCR_SCAN_DEPTH
#define EMU68_CCR_SCAN_DEPTH    20
#endif
#ifndef EMU68_SLOWDOWN_ADDR_MAX
#define EMU68_SLOWDOWN_ADDR_MAX   0x00200000u
#endif
#ifndef EMU68_CHIP_SLOWDOWN_DEFAULT
#define EMU68_CHIP_SLOWDOWN_DEFAULT 0
#endif
#ifndef EMU68_DBF_SLOWDOWN_DEFAULT
#define EMU68_DBF_SLOWDOWN_DEFAULT  0
#endif
#define CPUMODEL_68EC020        0
#define CPUMODEL_68040          1
#define CPUMODEL_68060          2       /* "68060+" - 060 presentation, nothing deprecated */
#define CPUMODEL_IS_020(m)      ((m) == CPUMODEL_68EC020)
#define CPUMODEL_IS_040(m)      ((m) == CPUMODEL_68040)
#define CPUMODEL_IS_060(m)      ((m) == CPUMODEL_68060)
#define CPUMODEL_HAS_040_REGS(m) ((m) != CPUMODEL_68EC020)
#ifndef EMU68_060_ANSWER_PCR
#define EMU68_060_ANSWER_PCR    1
#endif
#define CPUMODEL_NAME(m)        (CPUMODEL_IS_060(m) ? "68060+" \
                                 : (CPUMODEL_IS_040(m) ? "68040" : "68EC020"))
#ifndef EMU68_CPU040_DEFAULT
#define EMU68_CPU040_DEFAULT    CPUMODEL_68EC020
#endif

#ifndef EMU68_CPU_HZ
#define EMU68_CPU_HZ            800000000u
#endif
#define EMU68_HOST_BIG_ENDIAN   1
#define EMU68_HAS_SETEND        1
#define EMU68_DEF_BRANCH_TAKEN  0
#define EMU68_DEF_BRANCH_AUTO   1
#define EMU68_DEF_BRANCH_AUTO_RANGE 16
#define EMU68_INSN_COUNTER      1
#ifndef EMU68_MAX_LOOP_COUNT
#define EMU68_MAX_LOOP_COUNT    8
#endif
#ifndef EMU68_BRANCH_INLINE_DISTANCE
#define EMU68_BRANCH_INLINE_DISTANCE 8191
#endif
#define EMU68_INLINE_MIN_ADDRESS 0x01000000
#define EMU68_INLINE_ROM_LO 0x00f80000u
#define EMU68_INLINE_ROM_HI 0x00ffffffu
#define EMU68_INLINE_ALLOWED(a) \
    (((uintptr_t)(a) >= EMU68_INLINE_MIN_ADDRESS) || \
     (((uintptr_t)(a) >= EMU68_INLINE_ROM_LO) && ((uintptr_t)(a) <= EMU68_INLINE_ROM_HI)))
#define EMU68_USE_RETURN_STACK  1
#define EMU68_WEAK_CFLUSH       1
#define EMU68_WEAK_CFLUSH_LIMIT 0x7FFFFFFF

#ifndef VERSION_STRING_DATE
#define VERSION_STRING_DATE ""
#endif

#define KERNEL_SYS_PAGES        16
#define KERNEL_JIT_PAGES        32
#define KERNEL_RSRVD_PAGES      ((KERNEL_JIT_PAGES) + (KERNEL_SYS_PAGES))

#define EMU68_LOG_FETCHES       0
#define EMU68_LOG_USES          0

/* Z3660: serve the RTG/SCSI register window ($50000000 + 0x0000..0x5FFF) with a direct call to the
 * seam instead of a data abort. ON in every build on purpose: a lever that needs a -D never gets
 * enabled when someone else runs plain `make`, and this one is a behaviour change that has to be
 * present when it is measured. It needs an ARMv7 seam target (the ps_read_ and ps_write_ calls).
 *
 * The fixed-bank fast path (EMU68_BANK_FASTPATH) stays separate and off: what made IT unsafe on
 * this board was amiga_is_fixed_bank_addr() and the static-address branch. This one only tests
 * "is the effective address inside the window" at run time.
 */
/* OFF while the register-window path is being debugged: with it on the guest hangs in the
   Kickstart bus-error handler (00f80162) and never reaches the boot; with it off the machine
   boots. Turn it back on only with a build that has been measured to boot. */
/* The dynamic guard is the only mechanism that can serve the driver's registers[(b)>>2]: the base
   comes from autoconfig, so no address is a translate-time constant. Arm it together with a
   one-unit JIT disassembly dump around the m68k code that does the access, to check the branches. */
/* ---- BANKS OFF. Every access stays a native ldr/str and the MMU does the work ----------------

   Measured baseline for the RTG performance question: with the bank out of the picture entirely,
   the frame buffer (window +0x200000 onward) is already mapped straight onto DDR at 0x18000000
   with core0's own cache policies (boards_z3660.c, "RTG: memory sections set"): write-through for
   the frame buffer and the overlay the FPGA reads, write-back for SOFT3D RAM, non-cacheable for the
   SOFT3D registers and ethernet. A guest store there is a plain ARM store to DDR - no trap, no
   bank, no call.

   The only part of the window that still costs a data abort is the REGISTER megabyte
   (window +0x000000..+0x1FFFFF), which is MMU_TRAP on purpose: those reads and writes are answered
   by core0 over the OCM, and the JIT's data-abort router is what drives that.

   So if RTG drawing feels slow, the frame buffer path is NOT the reason and the bank would not
   help it. Turning the bank back on only ever touches the register path.

   To re-enable: define Z3660_JIT_BANK_RTG (and Z3660_BANK_STEP2 for the table call). */
/* CHIPSET_BACKEND alone is not enough: the minimig variant defines it too (with CHIPSET_AXI, the
   FPGA chipset on the DE10-Nano). The Z3660's backend is the one WITHOUT CHIPSET_AXI - the same
   test src/armhf/vectors.c uses - so these stay out of every other build. */
#if !defined(__aarch64__) && defined(CHIPSET_BACKEND) && !defined(CHIPSET_AXI) && !defined(Z3660_JIT_BANK_RTG)
#define Z3660_JIT_BANK_RTG 1
#endif
#if defined(Z3660_JIT_BANK_RTG) && !defined(Z3660_GATE_TRACE)
#define Z3660_GATE_TRACE 1
#endif
/* Z3660_BANK_STATIC_GATE: keep the asm trampoline for accesses whose address is a translate-time
   constant (`move.b $50002030,d0`). OFF: a full boot never takes it - no [JIT:GATE] line appears in
   the log, because the Kickstart gets the RTG base from autoconfig and always indexes through a
   register. The trampoline pushes onto the guest's stack (sp IS the m68k A7 here), which is the
   mechanism that has already reset this machine twice, so it is not worth carrying for a path the
   guest never executes. Define it back only if a test shows an absolute access being missed. */
/* #define Z3660_BANK_STATIC_GATE 1 */
/* Bisect switch: with Z3660_BANK_GUARD_OFF the gate and the call stubs stay compiled in, but no
   range test is emitted around the accesses. It proved the guard (not the gate) broke the boot;
   the guard now uses the fixed r9 scratch instead of an allocator register, so this stays off.
   Uncomment to re-run the bisect. */
/* #define Z3660_BANK_GUARD_OFF 1 */
#if !defined(__aarch64__) && defined(CHIPSET_BACKEND) && !defined(CHIPSET_AXI) && !defined(Z3660_BANK_DYNAMIC)
#define Z3660_BANK_DYNAMIC 1
#endif
/* Dump the unit that translates the SCSI driver's register access (0x0800CE58 region is the
   driver copy; the accesses themselves are at whatever PC the routine sits at).
   OFF by default since the branch bug was found and fixed: the dump floods the console with
   several hundred [JIT] lines and eats the tail of the boot log, which is exactly where the
   crash evidence lives. Turn it on by defining Z3660_BANK_DUMP yourself. */
#if defined(Z3660_BANK_DUMP) && !defined(Z3660_BANK_DUMP_LO)
#define Z3660_BANK_DUMP_LO 0x00F80000u
#define Z3660_BANK_DUMP_HI 0x00F80600u
#endif

/* ---- Bank emitter bring-up switches (see .hermes/z3660-bancos-traspaso.md) ------------------
   Each one is a single step, verified on the board before the next goes on:

     STEP1 (default, no switch)  the access goes through z3660_bank_load_offset(), which emits the
                                 native instruction with full offset handling. Boots. ddb167fb.
     STEP2                       the access is served from the page table inside the register
   *                             window, with a run-time range test. NOT YET BOOTING.

   Uncomment STEP2 alone to try it; it implies STEP1 being compiled but bypassed. */
/* STEP 2 IS PARKED. With it on the guest reaches PC=0 in the extended ROM on the first unit after
   the table call is emitted, and four separate theories about why have all been wrong (literal
   rebasing, table-entry rebasing, the allocator returning one register twice, the ldr_offset
   argument order). What IS established with hardware evidence:
     - the block the emitter produces is correct (e7965105 / e5956000 / e12fff36, checked against
       the encoders and against the unit dump);
     - the table and its entries hold valid link-time addresses;
     - STEP 1 alone (same config, Z3660_BANK_STEP2 off) boots to the desktop.
   So the fault is in something the table call touches that the plain path does not, and it needs
   a fresh look rather than another guess. Parked deliberately, not because the idea is wrong. */
/* STEP 1B: table filled and read, but no call through it. See M68k_EA.c. */
#define Z3660_BANK_STEP1B 1
/* STEP 1C: reserve the slots the range test and the call will use, filled with NOPs. */
/* #define Z3660_BANK_STEP1C 1 */
/* STEP 1D: the slots become a real blx into C; the plain access after it is unchanged.
   PARKED: every variant that emits `blx` from the generated code eventually killed the boot, and
   the register the allocator hands out for parking lr turns out to be one the unit's own prologue
   saves - so the guest loses that register. The mechanism is understood now, the wiring is not
   safe yet. See references/emit-unit-budget.md. */
/* #define Z3660_BANK_STEP1D 1 */
/* How many bank calls may go into ONE translation unit. Each costs ~7 ARM words (~28 bytes) and the
   allocator only reserves EMU68_XLAT_WORST_UNIT (2048) per unit; going past it is silent, the unit
   runs into the next one and the guest ends up executing whatever is there. Measured: the unit at
   m68k 00f8025c reached 2080 bytes and killed the boot. Once this budget is spent the plain access
   is used for the rest of the unit. */
#define Z3660_BANK_MAX_CALLS_PER_UNIT 6u
/* STEP 2: range test + call through the table.
   PARKED 2026-10-28: this is the first step that makes the emitted code CALL the bank, and it
   does - the dump shows 124 words with `ldr r6,[pc]` / `.word z3660_bank_table` / `ldr r6,[r5,r6]`
   / `ldr r6,[r6]` / `blx r6`, and the handlers run. But the guest then reboots 19 times in a row
   (OVL=0 x19, stuck at PC=00f80162). Register collisions were ruled out (page/fn/save_in all
   distinct now, and save_in never even fires because only r1 is mapped). The remaining suspect is
   the value the bank RETURNS: `mov_reg(dest,0)` is skipped when dest==0, i.e. when the destination
   register IS r0 - `0` is used both as "no destination" and as the number of r0. */
/* Bisection RESULT 2026-10-28: with the range test and NO blx the boot works (100 words, this
   image). With the blx it reboots. So the range test, the branches and register `t` are fine and
   the call is what breaks.

   WHY the call breaks, answered by reading Z3660_emu: its JIT does the same table+blx
   (jnf_MEM_READMEMBANK) and works because it has (a) reserved REG_WORK1/2/3 that no guest value
   ever occupies, (b) prepare_for_call_1() = flush_all(), (c) prepare_for_call_2() which
   disassociates every non-call-saved register holding a live value and trashes the flags. Emu68
   has no live-value model per instruction and no reserved registers, so an emitted call cannot be
   made safe by patching M68k_EA.c.

   Reproducing it needs REG_WORKx + a prepare_for_call in jit_r10c.c / RegisterAllocator.c. */
/* #define Z3660_BANK_STEP2 1 */

/* ============================================================================================
   RESULTADO FINAL DE LA INVESTIGACION DEL BANCO (2026-10-28), leido en mschulz/master:

   Emu68 NUNCA emite una llamada desde el codigo generado. `blx` no aparece ni una vez en src/
   ni en include/; el encoder bl() existe pero ningun traductor m68k lo usa. Lo que si aparece es
   bx_lr(), SIEMPRE para cortar el unit y volver al dispatcher: ver M68k_MULDIV.c, que emite lo
   que cabe nativo y termina en EMIT(ctx, bx_lr()).

   Ese es el contrato: (1) el codigo generado hace aritmetica y ldr/str; (2) al final bx lr
   vuelve al dispatcher; (3) lo complejo se saca del unit.

   Z3660_emu si puede emitir blx porque su JIT tiene live.state[]/live.nat[] y REG_WORK1/2/3
   reservados, y prepara cada llamada con flush_all() + free_nreg(). Emu68 no tiene modelo de
   valores vivos ni registros reservados: no es un bug, es otro diseno de JIT.

   => El banco tabla+blx NO CABE en Emu68 sin reescribir el traductor. La via nativa es el DATA
      ABORT (el ldr falla, el unit se corta, C lo sirve) y la via que SI es del diseno es la de
      MULDIV: cortar el unit y volver al dispatcher cuando el acceso es a la ventana RTG.
   ============================================================================================ */
/* Bisection DONE 2026-10-28: with the handler returning a constant the boot still rebooted, so
   the fault was never in z3660_board_read_32 - it was the emitted block clobbering guest
   registers (t, page and fn were taken from the allocator and written without a single check). */

#endif /* _CONFIG_H */

