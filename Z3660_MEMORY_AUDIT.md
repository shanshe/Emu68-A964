# Z3660 build: memory-map audit

Generated from CMakeLists.txt (all .c files referenced) - 2026-10-11 21:45.
Only 4 of the      113 files are z3660's own.

## Files per directory
```
  29 src/math
  16 src/de10nano/agent3d
  13 src/de10nano/agent3d/mgl
  11 src
   8 src/de10nano/zz9000
   8 src/de10nano
   4 src/z3660
   4 src/boards
   4 src/armhf
   3 src/raspi
   3 src/de10nano/uaesnd
   3 src/aarch64
   2 src/virt
   2 src/pistorm
   2 src/pine64
   1 src/de10nano/mhi
```

## Address constants in the foreign ports (suspects to review)
### src/de10nano
```
  35 0xFFFFFFFFu
  17 0xFFFFFFFF
  14 0xffffffff
   9 0x7FFFFFFFu
   8 0x3F800000u
   7 0xffff0000u
   7 0xFFFFFC00u
   7 0xFFFF0000
```
### src/raspi
```
   4 0xc0000000
   4 0x00800000
   3 0xffff0000
   3 0xf2003004
   3 0x00100000
   2 0xffffffff
   2 0xfff00000
   2 0xf2003008
```
### src/pistorm
```
  15 0xffffec
   7 0x100000u
   6 0xf2003008
   6 0x000F0000u
   4 0xffffff
   4 0xf2003004
   4 0xdfffff
   4 0xde0000
```
### src/virt
```
   5 0x09000000
   2 0x00001000
   1 0xf2201000
   1 0x40000000
   1 0x10000000
   1 0x00000000
```
### src/pine64
```
   8 0xff1a0000
   2 0xf8000000
   1 0x08000000
```
### src/boards
```
   1 0x9fffff
   1 0x200000
   1 0x1e0aeb68
```

## Found live on the board (data aborts this session)
- 0xC0103000 / 0xC0103140 - Pi scratch (bus SDRAM); unmapped on the Zynq
- 0xF2003004 / 0xF2003008 - Pi system timer; unmapped, killed start_emu()
- 0x286DC7C0 - Pi debug scratch, inside the A7<0x1000 trap path
- 0xFF000044 - written by JIT'd code; suspect the guest autoconfig mapping

## Plan
1. Prune the variant list: drop the other machines' ports (raspi, virt, pistorm, pine64) and the DE10-only devices (zz9000, agent3d/mgl, uaesnd, mhi).
2. For every file that stays, contrast its address constants against Z3660_emu/src/lscript.ld and the address map of the design.
3. Keep from the DE10 base only what is CPU (same Cortex-A9) and JIT/math: src/math, src/armhf, src/boards.
