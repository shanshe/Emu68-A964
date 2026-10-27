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
/* Bank ON with the gate instrumented: the branch bug is fixed and confirmed, so what is left is
   the gate itself. A breadcrumb in the diag page says whether it was entered and whether
   ps_read_32 returned. */
/* Bank ON. The control run with this guard disabled booted, so the baseline is sound and any
   remaining failure comes from the code the bank emits. The three forward branches are fixed
   (b_cc already subtracts 2 - passing the pc-relative value made it subtract twice). */
#if !defined(__aarch64__) && defined(CHIPSET_BACKEND) && !defined(Z3660_JIT_BANK_RTG)
#define Z3660_JIT_BANK_RTG 1
#endif
#if defined(Z3660_JIT_BANK_RTG) && !defined(Z3660_GATE_TRACE)
#define Z3660_GATE_TRACE 1
#endif
/* Bisect switch: with Z3660_BANK_GUARD_OFF the gate and the call stubs stay compiled in, but no
   range test is emitted around the accesses. It proved the guard (not the gate) broke the boot;
   the guard now uses the fixed r9 scratch instead of an allocator register, so this stays off.
   Uncomment to re-run the bisect. */
/* #define Z3660_BANK_GUARD_OFF 1 */
#if !defined(__aarch64__) && defined(CHIPSET_BACKEND) && !defined(Z3660_BANK_DYNAMIC)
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
/* #define Z3660_BANK_STEP2 1 */

#endif /* _CONFIG_H */

