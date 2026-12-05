# Patching the submodules so the tree builds anywhere

`external/capstone` and `external/tiny-stl` are pinned to 2020-2021 revisions whose build
system predates CMake 4, and whose sources predate GCC dropping the implicit
`<inttypes.h>`/`<stdlib.h>` includes. Neither will configure or compile as they are:

    CMake Error at external/capstone/CMakeLists.txt:1 (cmake_minimum_required):
      Compatibility with CMake < 3.5 has been removed from CMake.
    CMake Error at external/capstone/CMakeLists.txt:18 (cmake_policy):
      Policy CMP0048 may not be set to OLD behavior because this version of CMake
      no longer supports it.

Until now the fix lived as uncommitted edits inside both submodules - `git status` showed
them as ` m external/capstone` and everybody walked past it. That meant nobody could build
this branch from a clone, and neither could we after a `git submodule update`.

The two patches here are those edits, so they travel with the repository.

## Build recipe (verified from an empty directory)

    git clone --recursive <this repo> Emu68-A964
    cd Emu68-A964
    git -C external/capstone  apply "$PWD/patches/capstone-modern-toolchain.patch"
    git -C external/tiny-stl  apply "$PWD/patches/tiny-stl-modern-toolchain.patch"
    cmake -B build-z3660 -DTARGET=zynq7000 -DVARIANT=z3660 \
          -DCMAKE_TOOLCHAIN_FILE=toolchains/arm-elf.cmake
    cmake --build build-z3660 -j18

`build-z3660/Emu68.img` comes out at 3067936 bytes for `-DTARGET=zynq7000 -DVARIANT=z3660`
and is what `~/git/z3660_dev` reads (`EMU68_IMG` in its Makefile) - that `make` does not
compile Emu68, it only re-links core 0 around the image.

Reproducible: a clean clone and a long-lived working tree produce byte-identical `.text`
(759372 bytes). The image's Build ID differs by exactly its 20-byte SHA-1 because the
linker hashes the ELF, and the ELF embeds the build directory in its debug info. Nothing
to chase.

## Notes

* Apply the patches *after* `git submodule update --init --recursive`, and reapply them if
  you ever run it again: submodule content is not part of the commit, the gitlink is.
* `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` gets past the first CMake error but not the second:
  capstone does `cmake_policy(SET CMP0048 OLD)` and CMake 4 removed that behaviour.
* The `-include inttypes.h -include stdlib.h` route does not replace the source edits: with
  this toolchain (ArmGNUToolchain 15.2.rel1, gcc 14.2.1) the `PRI*64` macros are behind
  `#if __int64_t_defined` and stay undefined even when `<stdint.h>` is forced in first.

Longer term these two belong in forks of capstone and tiny-stl, with `.gitmodules`
pointing at them and the gitlinks moved to the patched commits - then `--recursive` alone
is enough and this file goes away.
