# Bank table for the Z3660 register window in Emu68

Replacing the range-guard invented in this port with the mechanism UAEJIT already uses
(`jnf_MEM_READMEMBANK` / `jnf_MEM_WRITEMEMBANK` in
`Z3660_emu/src/uae/jit/compemu_midfunc_arm2.cpp`).

## Why

Every failure so far comes from one design decision: checking the address against a range
*inside* the generated code. That needs a branch over the memory access, a patched jump, a
scratch register from the allocator and a data hole in the instruction stream. Each of those
broke in turn (branch landing on the gate, allocator spill, r9, and finally `calls=0` with the
gate never entered at all).

UAEJIT does not branch. It indexes a table of 64 K pointers with the top 16 bits of the address
and tail-calls whatever handler that page names:

```c
LSR  r1, adr, #16
LDR  r3, [r2, r1, LSL #2]     // r2 = table base,  mem_banks[adr >> 16]
LDR  r3, [r3, #offset]        // -> get_long / put_word / ...
CALL r3
```

No branch, no patch, no scratch, no assumption about where the window lives: the table is filled
at autoconfig time with whatever address core0 assigned.

## The table

- `addrbank` is an array of 6 function pointers followed by other fields; the JIT only uses the
  first six:
  `get_long(0) get_word(8) get_byte(16) put_long(24) put_word(32) put_byte(40)` on 32-bit ARM
  (`SIZEOF_VOID_P * n`).
- One entry per 64 KB page: `page = addr >> 16`.
- For Z3660: pages covering `$50000000 + 0x00000..0x05FFF` point at the *register* bank; the rest
  of the RTG window points at the *RTG RAM* bank; everything else points at the default RAM
  handlers.

## What is already there

`Z3660_emu/src/uae/uae_emulator.cpp` has the whole thing, and it can be read as the spec:

- `rtg_regs_bank` (l.1000) and `rtg_bank` (l.1007): the two banks.
- `rtg_regs_read_32/16/8`, `rtg_regs_write_32/16/8` (l.468..590): the handlers. They subtract the
  autoconfig base, mirror into `Z3660_RTG_BASE`, and route `add < 0x2000` to the RTG registers
  and `add >= 0x2000` to SCSI/floppy (with the `add < 0x400 || add >= 0x600` floppy split).
- `init_rtg_bank()` (l.1057): `RANGE_MAP` fills the pages.
- `regs.mem_banks = (uintptr)mem_banks` (compemu_support_arm.cpp:2238): the base the JIT loads.

## Plan

### 1. Table storage in Emu68

`u32 table[65536]` in core1 RAM (256 KB), aligned. Filled once at startup with the *default*
handler set, so an unfilled page behaves exactly like today's plain access.

Not a `malloc`: the JIT reads it from generated code with no MMU fault expected, so it must be a
fixed, always-mapped page like the diag page at `0x3F000000`.

### 2. Handlers

Six entry points with ARM AAPCS signatures, reachable from generated code:

```c
u32  z3660_reg_r32(u32 addr);   void z3660_reg_w32(u32 addr, u32 val);
u32  z3660_reg_r16(u32 addr);   void z3660_reg_w16(u32 addr, u32 val);
u32  z3660_reg_r8 (u32 addr);   void z3660_reg_w8 (u32 addr, u32 val);
```

Each mirrors UAEJIT's `rtg_regs_*`: `add = addr - rtg_base`, then
`add < 0x2000` -> RTG register, else SCSI/floppy. They call the existing `ps_read_32` /
`ps_write_32` seam, so nothing new reaches core0.

### 3. Filling the table

At the point where the port learns the RTG autoconfig address (the same place `rtg_base` is set
today), walk the 8 pages of the register window and point them at the six handlers, and the rest
of the RTG span at the plain RAM handlers.

### 4. Emitting the access

In `M68k_EA.c`, replace the whole of `z3660_bank_guard` / `z3660_bank_skip` /
`z3660_bank_guard_end` with a single sequence emitted in the same place the `ldr`/`str` goes:

```
LSR   tmp, addr, #16
LDR   tmp, [table_base, tmp, LSL #2]
LDR   tmp, [tmp, #handler_offset]      ; offset from size and direction, a link-time constant
BLX   tmp
```

`table_base` is a PC-relative literal like the existing gate address word. The result lands in
`r0` (reads) or is taken from `r1` (writes), matching the AAPCS.

### 5. Removing the old machinery

Delete `Z3660_BANK_GUARD_OFF`, `Z3660_BANK_RTG_ONLY`, `z3660_bank_skip`, `guard_end`, the patched
`b` and the `g_z3660_bank_call` state. Nothing else in the port depends on them.

## Verification

1. **It must boot.** Same tree that boots with the bank off, now with the table. If it does not,
   the table or the handler offsets are wrong, and the first thing to check is that an unfilled
   page still behaves like a plain access.
2. **`[Z3660:SHM]` must show accesses.** The counters in `boards_z3660.c` already measure the
   seam; if the table works, `sh_read_rtg`/`sh_write_rtg` see traffic from the guest during boot,
   long before any driver runs.
3. **Then the point of all this:** the Cavallery test, 7 FPS -> 34 FPS.

## Risks

- The handler offsets are `SIZEOF_VOID_P`-dependent; they are 0/8/16/24/32/40 on 32-bit ARM and
  the build is 32-bit, but assert them at compile time rather than hardcode the numbers.
- Generated code calls the handlers with the guest's stack and whatever state the unit was in.
  The old gate had `push`/`pop` around the call for exactly this reason; the table version must
  keep whatever frame the AAPCS call needs and nothing more.
- If a page is hit before the table is filled, the result must be a plain access, not a fault.
  That is why the table starts pre-filled with the default handlers.
