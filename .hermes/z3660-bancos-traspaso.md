# Z3660 / Emu68 — bancos de registros: estado y cómo continuar

Documento de traspaso. Escrito al cerrar la sesión del 2026-10-27.
Todo lo que hay aquí está verificado en hardware o leyendo el código, salvo lo marcado **SUPOSICIÓN**.

---

## 0. RESUMEN: el banco está APARCADO (2026-10-27, fin de sesión)

### LA RESTRICCIÓN DE FONDO: en este port el `sp` del ARM **es** el `A7` del invitado

Cuatro intentos de dar al banco un frame. Los cuatro fallaron, y el cuarto explica a los tres
anteriores:

| # | Pila usada | Qué pasó |
|---|---|---|
| 1 | la del invitado (`push` literal) | Interrupción con el frame abierto desplazó el frame de IRQ de `@08002310` a `@080022f8` (24 B = 3 accesos × 8) y el invitado reseteó desde `00f81588`. |
| 2 | `0x30400000` (dentro de la imagen) | Pisó memoria viva: `D3 = 0x0500a0e1` (¡un opcode ARM!), `A5 = 0x30400000`, reset. |
| 3 | `tlsf_malloc` → `0x30801060` | Es donde el ICache emite su código temporal (`Temporary code at 0x30801060`). JIT parkeado, `overrun=30592`. |
| 4 | `0x34800000` (primer MB tras el pool) | **Mismo park que el 3, byte por byte**: `insn=e8bd0430`, `far=00000400`, `overrun=30592`. |

El intento 4 es el que da la respuesta: cambiar la dirección de la pila **no cambió nada**. El park
ocurre en `m68k PC=00f0003e`, que es donde el extended ROM ejecuta `lea $400,a7`, y el `A7` del
invitado queda en `$400`. A continuación el JIT emite su propio `pop {r4,r5,r10}`
(`insn=e8bd0430` — **no** es el `e8bd501e` del banco) y el ARM hace un translation fault porque
`$400` **como dirección virtual del ARM** cae en la sección 0, que no está mapeada
(`[Z3660:PARK] mmu: far=00000400 sec=0 l1=00000000 dfsr=00000005`).

O sea: **el JIT mantiene el `sp` del ARM igual al `A7` del invitado**. No hay dos punteros de pila.
Cuando el invitado hace `lea $400,a7`, el `sp` del ARM pasa a valer `$400` y el JIT sigue emitiendo
`push`/`pop` contra él. Eso funciona en el arranque bueno porque `$400` está alcanzable en ese
instante; deja de funcionar en cuanto el frame del banco cambia el `sp` por su cuenta.

**Consecuencia, y es definitiva para el diseño actual:** un frame propio en el emisor no puede
funcionar mientras el JIT asuma que `sp == A7`. Cualquier versión del banco con `push`/`pop` fuera
de la pila del invitado deja al JIT con un `sp` que no espera, y la primera instrucción del traductor
que use `sp` revienta. Para seguir hay que **enseñar al JIT a restaurar `sp` desde `A[7]`** (o a no
tocar `sp` nunca), y eso es un cambio en `M68k_Translator.c`, no en el emisor del banco.

### Dónde está cada cosa

Se intentó reenganchar el emisor y **no se consiguió un arranque estable**. El árbol está de vuelta en
`92351fb` con **todo el trabajo guardado en `git stash`**, nada perdido.

| Dónde | Estado |
|---|---|
| `Emu68-A964` | `HEAD = 92351fb`, árbol limpio, `build-z3660` reconstruido (Build ID `85359139…`) |
| `z3660_dev` | `memorymap.h` revertido; `BOOT.BIN` regenerado con esa imagen |
| `z3660_dev_drivers` | `scsi.c` revertido (`PISCSI_BOUNCE_OFF = 0x100000`) |

`git stash list` en `Emu68-A964`:

| Stash | Contenido | Estado |
|---|---|---|
| `stash@{0}` | r12 en el frame, umbral 255, encoders locales, ROM→`page_ram`, traza del banco | **lo más avanzado, NO arranca** |
| `stash@{1}` | emisor paso 2 (un solo emisor + stubs) | NO arranca |
| `stash@{2}` | emisor con llamada incondicional | NO arranca |

**Regla para retomar: una variable por imagen, y una imagen que arranque entre medias.** El intento
falló por encadenar hipótesis; con el emisor puesto el síntoma cambió de forma tres veces y cada
flash era a ciegas. Plan de reenganche, de menos a más:

1. Banco ON con el emisor **vacío** (que devuelva `ptr` sin emitir). Debe arrancar igual.
2. Banco ON emitiendo sólo el `push`/`pop` del frame. Debe arrancar igual.
3. La llamada, sólo para `size == 4` y **sólo la página de la ROM**. Debe arrancar igual.
4. La llamada completa.

Si un paso rompe, ese paso es el bug. Y `z3660_bank_table_init/set_rtg/selfcheck` se quedan como están
en `92351fb` en todos los pasos: no son parte del emisor.

---

## 1. Dónde estamos

| Cosa | Estado |
|---|---|
| Rama | `~/git/Emu68-A964`, rama `wip/z3660-bringup-2026-10` |
| Punto de control bueno | **`92351fb`** — "fill the page table from the guest memory map at boot" |
| Qué hace ese commit | Tabla de 64 K páginas llena al arrancar. **El emisor NO está enganchado**: ningún acceso pasa por el banco. |
| Verificado | ALFA 1018 arranca hasta SCSI + 3 filesystems + 1280x800 con `selfcheck=0` |
| Pendiente | Enganchar el emisor del JIT para que los accesos usen la tabla |

Comprobar antes de empezar:

```bash
cd ~/git/Emu68-A964
git log --oneline -1          # debe decir 92351fb
git status --short            # solo external/* y .hermes/, nada de src/
git stash list                # dos stashes, ver §7
```

---

## 2. El objetivo, y por qué

Acceder a la ventana de registros RTG/SCSI hoy cuesta un **data abort** por acceso:

```
[Z3660:SHM] 8192 reg accesses: mean 346395 cycles   (arranque)
[Z3660:SHM] 8192 reg accesses: mean  62437 cycles   (sistema en marcha)
```

A 1067 MHz, 346.395 ciclos ≈ 324 µs por acceso. `Z3660_emu` (UAEJIT, 040) hace lo mismo en ~34 FPS. El objetivo es acceder por **tabla de bancos**, como `Z3660_emu`, sin excepción.

El usuario lo dejó claro: *"Tenemos que usar bancos sí o sí"*.

---

## 3. Cómo lo hace Z3660_emu (la referencia)

`Z3660_emu/src/uae/jit/compemu_midfunc_arm2.cpp`, `jnf_MEM_READMEMBANK` / `jnf_MEM_WRITEMEMBANK`:

```asm
LDR  r2, [r_regstruct, #mem_banks]   ; base de la tabla
LSR  r1, adr, #16                    ; índice de página
LDR  r3, [r2, r1, LSL #2]            ; entrada -> bloque de handlers
LDR  r3, [r3, #offset]               ; ->get_long / ->put_word / ...
BLX  r3                              ; (addr[, value])
```

Sin comparación de rango, sin branch, sin scratch. **La tabla decide**, el emisor no.

Offsets de los handlers en el bloque (`addrbank`, 32 bits): `0, 8, 16, 24, 32, 40`
(get_long, get_word, get_byte, put_long, put_word, put_byte). En este árbol se derivan de
`sizeof(uintptr_t)` en `z3660_bank_table.h`.

UAEJIT marca `special_mem` en un **pase de sondeo** antes de emitir. **Emu68 no tiene ese pase.**
Por eso la primera idea (marca por data abort) no podía funcionar: ver §6.

---

## 4. Qué está hecho y verificado en `92351fb`

`src/z3660/z3660_bank_table.c` — ver el fichero, está comentado en inglés. Resumen:

- `uint32_t z3660_bank_table[65536]` en `.bss`, alineada a 4096. Índice = `addr >> 16`.
- Tres bloques de handlers:
  - `page_ram` → `ldr`/`str` directo (RAM del invitado está identity-mapped)
  - `page_seam` → `ps_read_32` / `ps_write_32` (chipset, ROM, Zorro, **y el default**)
  - `page_regs` → `z3660_board_read_32` / `write_32` (ventana RTG/SCSI)
- `z3660_bank_table_init()` rellena el mapa entero. Llamada desde **`z3660_boards_init()`**
  (`boards_z3660.c:1597`), es decir antes de la primera instrucción del invitado.
- `z3660_bank_table_set_rtg(base, bytes)` repunta las páginas de la ventana en el autoconfig.
  **Es el único escritor después del init.**
- `z3660_bank_table_selfcheck(base, bytes)` → 0 = ok, si no el número del chequeo que falló.

Mapa:

| Rango | Handler |
|---|---|
| `$00000000-$001FFFFF` chip RAM 2 MB | `page_seam` (por el bus) |
| `$07800000-$07FFFFFF` mother RAM 8 MB | `page_seam` (por el bus) |
| `$08000000-$0FFFFFFF` Z3 RAM | `page_ram` (DDR identidad) |
| `$40000000-$47FFFFFF` ventana Z3 | `page_ram` (DDR identidad) |
| `$0F00000-$FFFFFF` ROM extendida + Kickstart | `page_ram` (DDR identidad, cacheada RO) |
| `$DFF000` chipset, Zorro II, autoconfig | `page_seam` |
| todo lo demás | `page_seam` (default) |
| ventana RTG (tras autoconfig) | `page_regs` |

**La regla no es "¿es memoria?" sino la de `guest_read_32()` (`start_z3660.c:627`):**
`a < 0x200000 → ps_read_*` (lo contesta la placa por el bus, y esa zona está `MMU_TRAP`);
`a ≥ 0x200000 → ldr/str directo a DDR` (identidad). Por eso la ROM va a `page_ram` y el
motherboard RAM y el chip RAM al seam. Mandar la ROM al seam devuelve basura: medido, la palabra en
`$F803D2` volvió `$C2F743F9` donde la ROM tiene `$0B042D40`.

**El default nunca es 0.** Un 0 no es "sin asignar": es `ldr` desde la dirección 0. Ver §6.

---

## 5. Qué falta: enganchar el emisor

Los **cuatro** sitios que emiten todo acceso a memoria del invitado están en `src/M68k_EA.c`:

| Función | Línea aprox. |
|---|---|
| `load_reg_from_addr_offset` | 719 |
| `load_reg_from_addr` | 919 |
| `store_reg_to_addr_offset` | 1017 |
| `store_reg_to_addr` | 1212 |

Todo lo demás (`EMIT_LoadFromEffectiveAddress`, `EMIT_StoreToEffectiveAddress`) las llama.
No hay más sitios: **son cuatro**.

La secuencia que hay que emitir (verificada a mano contra el ensamblador):

```asm
add  ea, base, #offset      ; dirección efectiva en un registro YA reservado (reg_d16)
push {r0,r1,r2,r3,lr}       ; e92d401f  — ABI COMPLETO
mov  r0, ea
movw ip, #stub&0xffff       ; e301c...  — nunca literal pc-relativo
movt ip, #stub>>16          ; e34fc...
blx  ip                     ; e12fff3c
mov  ip, r0                 ; e1a0c000  — el resultado a ip ANTES del pop
pop  {r0,r1,r2,r3,lr}       ; e8bd401f
mov  dest, ip               ; e1a0d00c  — después del pop
```

Los seis stubs están en el bloque `asm(...)` al principio de `src/M68k_EA.c` y llaman a
`z3660_bank_stub_read8/16/32` y `z3660_bank_stub_write8/16/32` (en `z3660_bank_table.c`),
que resuelven la página con `page_of(addr)->...`.

**Reglas que no se pueden saltar** (todas costaron una imagen):

1. **`push`/`pop` deben cubrir r0-r3**. El allocator reparte r0..r8
   (`src/armhf/RegisterAllocator.c`, `for (i = 0; i < 9; i++)`), y r9 es `REG_EMIT_TMP`
   con `-ffixed-r9`. r4-r8 los preserva el compilador C, r0-r3 no.
2. **El resultado se saca por `ip`**, porque el `pop` restaura r0 con su valor previo.
3. **`size == 0` NO es un acceso.** `EMIT_LEA` llama a `EMIT_LoadFromEffectiveAddress(ptr, 0, ...)`
   para calcular una dirección y no leer nada. Enrutarlo por el banco hace una lectura real.
   Medido: `lea (d16,pc),a5` en `$F80170` devolvió `a5=0100001c`.
4. **Nunca `r14` como temporal.** `z3660_bank_table_call` hace `push {lr}`: usar r14 para un
   offset guarda el offset sobre la dirección de retorno y el `bx lr` del invitado salta a
   `0x675fddf7`. Usar `ip` (r12) o `reg_d16`.
5. **Nunca literal pc-relativo para la dirección del stub.** Se leyó `675fd5f7` y `blx` saltó a 0.
   Usar `movw`/`movt`.
6. **El registro de la EA debe ser uno ya reservado por la función** (`reg_d16`), no uno nuevo:
   si coincide con `base` o con el destino, el cálculo se pisa a sí mismo.

---

## 6. Trampas de diagnóstico (esto ahorra horas)

Cada una de estas me hizo perseguir un fantasma:

| Síntoma | Qué era |
|---|---|
| `[JIT:EXC] faulting ARM insn @ fffffffc = 675fddf7` | **Basura inventada.** `vectors.c` imprimía `*(lr-4)` y `lr` era 0, así que leía `0xFFFFFFFC`. Ya corregido: sólo lee si `lr` cae en el JIT pool. |
| `[Z3660:GATE] calls=581437450` | Contadores en la página `0x3F000000`, que está **compartida** con el mailbox de excepciones, dos slots RTE y el registro de bus error. Usar **globals propios en `.bss`**. |
| `selfcheck=10`, `selfcheck=16` | Índices de página escritos a mano. `$08000000>>16` es `0x800`, no `0x080`; `$07800000>>16` es `0x780`, no `0x7800`. Usar `PAGE(addr)`. |
| `[Z3660:STACK] sp=c00f8690 low=ff98f800 - SP BELOW STACK` | Pila privada en OCM para la llamada C. El checker de pila del árbol la rechaza y para el core. Los stubs corren en la **pila del invitado**. |
| `a5=0100001c` en vez de `00f8018c` | Era el `size == 0` (LEA) enrutado por el banco. |
| `[DIAG:B] first=e82403e1` en vez de `"EXC1"` | Mi pila en `0xC00FE800` pisaba `CORE1_SCRATCH_VA` (`0xC00FE000`) y `CORE1_TRACE_VA` (`0xC00FF000`). |
| `g_dabt_m68k_pc` con valor del Kickstart | En un data abort ARM, **`regs[12]` es r12, no el PC m68k**. Si se vuelve a la idea de marcar por abort, el PC es `__m68k_state->PC`. |
| El invitado salta a un PC que parece un dato (`$A092002C`, `$0086002C`) | **`r12` (ip) es `REG_PC`**, no un scratch: el emisor lo pisaba para llamar al stub y la salida de unidad escribía el valor leído en `m68k->PC`. `push`/`pop` debe incluir r12 (como hace `M68k_LINEF.c`). |
| `boot step` distinto en cada arranque | core0 lee `0x31600008` y core1 escribe `0x30600008`: campo desfasado, DDR que nadie inicializa. Ignorarlo; el canal bueno es el marcador OCM (`bootprog`). |
| `FEAT_DESC magic` basura | Nadie la escribe: core0 no publica esa página. `feat_desc_apply()` sólo la usa para elegir levers y con magic mala deja los valores de compilación. No es un síntoma. |
| Un EA sale `base + 0x90000000` (o cualquier cosa rara) y el desplazamiento era pequeño | `add_immed`/`sub_immed` escriben el valor CRUDO en imm12, que en ARM es `rot<<8\|imm8`. Con 804 el "rot" sale 3 y la CPU resta `0x24 ror 6 = 0x90000000`. Sólo vale para ≤ 255; por encima, `movw`/`movt` + `add reg,reg,base`. |

---

## 7. Lo guardado en stash (dos intentos fallidos, con código reutilizable)

```bash
cd ~/git/Emu68-A964
git stash list
# stash@{0}: emisor paso 2: un solo emisor + stubs nuevos + contadores (ALFA 1019-1021)
# stash@{1}: emisor del banco: llamada incondicional + tabla estatica (ALFA 1005-1014)
```

- **`stash@{1}`** — versión "como UAE pero en los cuatro emisores a la vez". Tiene el mapa
  estático, `is_guest_ram()` (que hay que **borrar**, es un `cmp` disfrazado) y los stubs.
- **`stash@{0}`** — ya con el mapa bueno, un solo emisor, stubs nuevos llamando a
  `z3660_bank_stub_read*`. **Es el más avanzado**: falla con `FEAT_DESC` corrupta.

Para ver uno sin aplicarlo:

```bash
git stash show -p stash@{0} -- src/M68k_EA.c | head -100
```

---

## 8. RESUELTO: no había ni timeout ni corrupción. Era el PC.

**El timeout no existía.** El ack se da en `start_z3660.c:467-470`, más de cien líneas antes de
`z3660_boards_init()` (`:581`): entre medias van la consola, el heap, `init_vectors`,
`ps_setup_protocol`, `ps_pulse_reset` y la espera al reset del Amiga. Y el bucle de core0
(`Z3660/src/main.c:2356-2380`) **no expira**: a los 100 000 000 de vueltas imprime diagnóstico y
sigue esperando. Además `92351fb` ya rellena la tabla y arranca, y el mismo camino hace antes un
`memset` de 2 MB (`start_z3660.c:528-529`), ocho veces más grande.

**`FEAT_DESC` nunca estuvo corrupta: nadie la escribe.** En `~/git/z3660_dev/Z3660` no hay ni un
`FEAT_DESC`/`FTR1`/`0x46545231`. La página del espejo (`0x30700000+0x5100`) no la publica core0, así
que `feat_desc_apply()` (`:1200-1211`) encuentra basura, falla el magic y **deja los valores de
compilación**: no puede romper nada. Basura ahí es lo esperado en este port.

**El `boot step` que salía distinto en cada arranque tampoco era corrupción**: core0 lo lee de
`0x31600008` (`main.c:2370`, `:2385`), pero core1 escribe el breadcrumb en `0x30600008`
(`z3660_memmap.h:100`, `CORE1_LOAD_BASE = 0x30000000`). Es DDR que nadie inicializa, dentro del pool
del JIT. Ese campo está desfasado desde que la imagen pasó a `0x30000000`. El `progress marker
000007B0` era sano: es `bswap32(0xB0070000)`, el marcador "boot() ha empezado", que core0 imprime
sin byte-swap.

**El fallo real: `r12` no es scratch, es `REG_PC`.** El emisor metía la dirección del stub en `ip`
(`movw`/`movt ip`) y devolvía el resultado por `ip`, sin guardarlo. Pero `r12` es el PC del 68k
mientras corre la unidad: `M68k_Translator.c` lo avanza con `add_immed(REG_PC, REG_PC, ...)`, lo usa
como base de `(d16,PC)` (`M68k_EA.c:1545`) y **lo escribe en `m68k->PC` al salir de cada unidad**
(`M68k_Translator.c:606`, `:775`). Con el `mov ip, r0`, el primer acceso servido por el banco dejaba
el **valor leído** en el PC, y la salida de unidad lo guardaba en `m68k->PC`: de ahí los PC de
fantasía (`$A092002C`, `$0086002C`, con la misma mitad baja — son datos, no direcciones). Es también
la razón de que Emu68 haga `push {r12}`/`pop {r12}` en su propia llamada a C del FPU
(`M68k_LINEF.c:4796` y `:4906`).

Corregido en `z3660_bank_load_offset()`: `push {r0-r3,r12,lr}` (0x500F), resultado por `r9`
(`REG_EMIT_TMP`, muerto en ese punto) y `pop` que restaura `r12`; los stubs `emu68_jit_bank_*` ya no
hacen el baile de `r2` y devuelven por `r0` con `pop {r2,pc}`.

**Trampa nueva, para la tabla de §6:** el `z3660_bank_table_call()` de `92351fb` (código muerto,
nunca compilado) tiene dos errores de emisión además de este: `ldr_offset(15,12,4)` apunta una
palabra corta (necesita `8`, cae en el `b`) y `b_cc(AL,2)` es un **nop** en `superinc/ARM.h`
(`b_cc(cc,n)` codifica `n-2`), así que la palabra de datos se ejecutaría. Si algún día se engancha
esa variante, hay que arreglar las dos.

## 8.b Instrumentación puesta (2026-10-27)

En `z3660_bank_table.c`, todo en `.bss` propio (nunca la página `0x3F000000`):
`g_z3660_bank_calls`, un anillo de los **primeros 64** accesos con `{pc, addr, value, size|write}`,
y un **tripwire** que se dispara con la primera dirección efectiva que la máquina no decodifica
(>16 MB fuera de Z3/RAM/ventana). `z3660_bank_report()` lo imprime desde el bucle de despacho
(`start_z3660.c`), nunca desde el stub, que corre en la pila del invitado.

Qué mirar en el log:

```
[Z3660:BANK] N accesses through the bank[; FIRST UNDECODED ADDRESS xxxxxxxx from pc xxxxxxxx (r4)]
[Z3660:BANK]  0 pc 00f80xxx  r4 00f80xxx -> xxxxxxxx
...
```

- EAs y PC dentro de ROM/chip/chipset y el arranque sigue → el PC ya no se pisa.
- `FIRST UNDECODED ADDRESS` → sigue saliendo una dirección mal calculada; el `pc` de la misma línea
  dice en qué rutina del Kickstart.


---

## 8.c Lo que dijo la primera imagen instrumentada (ALFA 1022) — 2026-10-27

Con la corrección de `r12` el invitado pasa del tercer byte de la ROM extendida a **$F803AC**, y la
tabla sirve accesos de verdad (18 en la muestra). El PC ya no se pisa. Pero la traza destapó tres
defectos del banco, los tres demostrables leyendo el código:

1. **Chip RAM ($0-$1FFFFF) estaba en `page_ram`.** `z3660_build_section_map()` atrapa ese rango
   ("chip RAM ... all trapped") y `guest_read_32()` lo sirve por el bus
   (`a < 0x200000 ? ps_read_32(a) : DDR`). O sea: cada acceso a chip RAM por el banco hacía un
   `ldr` sobre una dirección atrapada → **data abort dentro del stub**, con el manejador corriendo
   por encima de un marco C que pertenece al código generado. Exactamente el coste que la tabla
   existe para quitar. Ahora esas páginas son `page_seam` (y el selfcheck 9 lo espera así).
2. **`seam_get_word/byte` y `seam_put_word/byte` usaban `ps_read_32`/`ps_write_32` con máscara.**
   En big-endian, una lectura `.w` en A es la mitad ALTA del long; `& 0xFFFF` devuelve la baja. Y
   `ps_write_32(a, v & 0xFFFF)` emite un ciclo de 32 bits donde el invitado pidió uno de 16. La
   cadena de referencia es `guest_read_16/guest_write_16` (`start_z3660.c:627-638`) →
   `ps_read_8/16/32`, `ps_write_8/16/32`. Ahora el banco usa esos.
3. **La ventana de registros igual:** `reg_get_word/byte` enmascaraban la lectura de 32 bits en vez
   de usar `z3660_board_read_16/8` (que eligen el carril por `a & 2` / `a & 3` y además ponen
   `g_reg_lane` para que la traza de registros sepa el tamaño del acceso). Corregido igual.

**Instrumentación añadida en esta imagen:** la traza registra ahora también `base`, el valor de
`r12` que el código generado pasa como segundo argumento al stub (el `mov r1, ip` de la secuencia).
Con `pc` (= PC de la unidad), `base` y `addr` se distingue si una dirección mala viene de una base
mala o de un desplazamiento mal emitido:

```
[Z3660:BANK]  0 pc 00f00006 base 00f00006  r4 00000010 -> 27000086
```

En la imagen anterior el único EA imposible era `70F80332` desde la unidad `00f80332` — que es la
instrucción `move.w $f8000e(pc),$22(a6)` de la Kickstart (A4kOS322, `$F80332`), cuya EA correcta es
`$F8000E`. La diferencia (`0x70000000` en el bit 30) y el hecho de que los cuatro accesos anteriores
fueran a chip RAM (los que ahora ya no abortan) apuntan a un efecto del abort dentro del stub; la
traza con `base` lo confirmará o lo desmentirá en el siguiente arranque.

---

## 8.d ALFA 1023: el invitado ya no se despeña, se para a propósito

La traza con `base` (r12 vivo) confirma que las bases son correctas y que **el único acceso malo de
toda la muestra es uno**: `pc 00f80332 base 00f80332 r2 70f80332 -> 0000ffff`. Es
`move.w $f8000e(pc),$22(a6)` de la Kickstart (`A4kOS322.rom`, `$F80332`), cuya EA correcta es
`$F8000E` y cuyo contenido real es `0x006F` — el EA sale `base + 0x70000000`. Todo lo demás (chip RAM
a `$401C`/`$4024`, los punteros `$43B7`/`$F8048F`, la lista de residentes) es coherente.

Y el destino no es un cuelgue del emulador: en `$F803E0` el Kickstart escribe
`move.w #$f0f,$dff180` (COLOR00) y en `$F803E8` ejecuta `bra.s $F803E8`, el **halt deliberado** del
arranque temprano. Se para porque el nodo de arranque que construye con ese `move.w` lleva `$FFFF`
en `$22(a6)` en vez de `$006F`.

`m68k->PC` no es fiable como "PC de la unidad" (sólo se sincroniza en algunas salidas: por eso hay
entradas con `pc 00f802a4` y `base 00f81e5e`); el valor bueno es `base` = r12.

ALFA 1024 lleva dos instrumentos para cerrarlo: `[Z3660:EMIT]` (los parámetros que recibe el emisor
en las 24 primeras emisiones: `size/base/off/dest/ea`) y el volcado de **una sola unidad** con sus
palabras ARM (`Z3660_BANK_DUMP` en `config.h`, ventana `$F80332-$F80336`), que imprime
`[JIT:DBG] unit 00f80332-...: N m68k insns, M ARM words` y luego el desensamblado.


## 8.e ALFA 1025: la causa era un inmediato rotado (y era mía)

El volcado de la unidad lo dejó a la vista. La traza de emisión fue honesta
(`19 size 2 base 12 (PC) off fffffcdc dest 0 ea 1`) y el ARM emitido para el primer acceso de esa
unidad era:

```
00000004: ldr  ip, [fp, #0x4c]        ; ip = REG_PC = $00F80332
00000008: sub  r1, ip, #36, #6        ; <-- el inmediato real es 0x90000000, no 804
...
```

`#36, #6` = `0x24 ror 6` = **`0x90000000`**, y `0xF80332 - 0x90000000 = 0x70F80332`: el EA que salía en
la traza, al bit.

**Por qué.** `add_immed`/`sub_immed` de `superinc/ARM.h` meten el valor **crudo** en el campo imm12,
y ese campo en ARM es `rot << 8 | imm8`. Sólo coinciden cuando el valor cabe en 8 bits (`rot = 0`).
Con 804 (`0x324`) el campo queda `rot = 3, imm8 = 0x24` y la CPU resta `0x24 ror 6`. Emu68 nunca cae
en eso porque para |offset| > 255 no usa `add/sub`: materializa la dirección con `movw`/`movt` y usa
el campo de desplazamiento del `ldr` (que **no** va rotado, son 12 bits planos) — de ahí el
`offset < -4095 || offset > 4095` del código original.

**Arreglo** en `z3660_bank_load_offset()`: `add/sub_immed` sólo para |offset| ≤ 255; de 256 en
adelante, `movw`+`movt`+`add reg,reg,base`. Verificado con el ensamblador para `off = -804`:

```
movw r1, #0xfcdc / movt r1, #0xffff / add r1, r1, ip   ->  $F8000E   (correcto)
```

Afectaba a cualquier acceso del banco con desplazamiento ≥ 256: en este arranque, el
`move.w $f8000e(pc),$22(a6)`, y también `$20e(a6)`, `$222(a6)`, etc. Los de ≤ 255 (`$26(a6)`, `$10(a6)`)
siempre estuvieron bien, que es por lo que casi todo lo demás cuadraba.

La instrumentación (`Z3660_BANK_DUMP`, `Z3660_BANK_EMIT_TRACE`) queda **apagada**: el volcado imprime
cientos de líneas por unidad y se come el final del log. Reactivar con ventana estrecha cuando haga
falta leer otra unidad concreta.

## 8.f ALFA 1026: la ROM iba al seam y tenía que ir a `page_ram`

Con el inmediato rotado arreglado el EA ya era correcto (`FIRST UNDECODED ADDRESS` desapareció), pero
el invitado seguía parándose en `$F803E8`. La prueba estaba en la traza anterior:

```
[Z3660:BANK] 17  r4 00f803d2 -> c2f743f9
```

La ROM en `$F803D2` contiene `0b042d40`. `ps_read_32`/`ps_read_16` van por el AXI/Amiga bus y ahí no
está la Kickstart: la ROM vive en DDR y el mapa de secciones la mapea **identidad, cacheada RO**
(`mmu_table[SEC_ROM] = EXTROM_PHYS | MMU_CACHED_RO`). La regla buena es la de `guest_read_32()`, no
"¿es memoria?": `a < 0x200000` → bus, `a >= 0x200000` → DDR directo. Por eso:

- ROM `$F00000-$FFFFFF` → `page_ram`
- motherboard RAM `$7800000-$7FFFFFF` → `page_seam` (está `MMU_TRAP`, la sirve la placa)
- chip RAM → `page_seam` (ya estaba)

El selfcheck 12/13/16 se ha actualizado a esa expectativa (antes afirmaba lo contrario, siguiendo la
tabla equivocada del §4 de este documento).

Además, `z3660_bank_report()` se imprime ahora también cuando salta el detector de `[JIT:HANG]`: en
ALFA 1025 el invitado se paró antes de llenar el anillo de 64 y el informe no salió nunca, que es
justo cuando más falta hace.

---

## 9. Cómo se compila y se prueba

El usuario compila y flashea **él**, siempre. No ejecutar `make` en la raíz ni `make bootbin`.

```bash
# build de core1 (Emu68) solo
cd ~/git/Emu68-A964 && make -C build-z3660 -j8

# ciclo completo: core0 + core1 + empaquetado + versión ALFA
cd ~/git/z3660_dev && make
```

- `make` en `~/git/z3660_dev` produce `Z3660_system/Alfa/sd_card/BOOT.BIN`.
- Verificar que el `.img` está **dentro** del BOOT.BIN antes de decir que está listo:

```bash
python3 -c "
import hashlib
img=open('/Users/shanshe/git/Emu68-A964/build-z3660/Emu68.img','rb').read()
bb=open('/Users/shanshe/git/z3660_dev/Z3660_system/Alfa/sd_card/BOOT.BIN','rb').read()
print(len(img), hashlib.md5(img).hexdigest(), 'in BOOT.BIN:', img in bb)"
```

- **Comprobar el `Build ID` del log** contra el binario. Varias imágenes seguidas tuvieron
  Build IDs distintos mientras se afirmaba que eran la misma.
- Si se cambia `CMakeLists.txt` o se añade un `.c`, borrar `build-z3660` y regenerar:
  el caché de CMake miente.

Config activa del usuario: EMU68, 060 @120 MHz, ARM 1067 MHz, AutoConfig RTG YES,
Z3 RAM 128 MB, 1280x720/800 16 bit, autoconfig `Z3 RAM at 40000000` / `RTG at 50000000`.

---

## 10. Ficheros que importan

```
~/git/Emu68-A964/
  src/z3660/z3660_bank_table.c    la tabla, los handlers, el mapa, el selfcheck
  src/z3660/z3660_bank_table.h    offsets del bloque, prototipos de los stubs
  src/z3660/boards_z3660.c        z3660_boards_init() -> llama a bank_table_init()
                                  autoconfig -> bank_table_set_rtg()
  src/M68k_EA.c                   los cuatro emisores + los seis stubs asm
  src/armhf/RegisterAllocator.c   qué registros reparte (r0..r8; r9 fijo)
  src/armhf/vectors.c             data abort; g_dabt_m68k_pc (ojo: es __m68k_state->PC)
  src/z3660/start_z3660.c         bucle de despacho, logs [JIT:*], FEAT_DESC

~/git/z3660_dev/Z3660_emu/        LA REFERENCIA. Leer antes de inventar:
  src/uae/jit/compemu_midfunc_arm2.cpp   jnf_MEM_READMEMBANK / WRITEMEMBANK
  src/uae/uae_emulator.cpp               rtg_regs_bank, RANGE_MAP
  src/uae/include/memory.h               struct addrbank, MEMORY_BANKS
```

---

## 11. Cómo trabaja el usuario (importante)

- **Responde en español. El código, en inglés.** Se queja si no.
- **Compila y flashea él.** Hay que decirle **explícitamente** qué recompilar y reflashear
  después de cada cambio, o se pierde.
- **Prefiere arquitectura simple** antes que superficie de API nueva.
- **Ante la duda, medir; no razonar.** Y leer el código real antes de proponer.
- Cuando el asistente afirma algo sin comprobarlo, lo desmiente. Tiene razón.
- Le gusta commitear en los puntos de control.

---

## 12. Primer mensaje sugerido para la sesión nueva

> Estamos portando el mecanismo de bancos de registros de `Z3660_emu` a Emu68 (repo
> `~/git/Emu68-A964`, rama `wip/z3660-bringup-2026-10`). Léete
> `~/git/Emu68-A964/.hermes/z3660-bancos-traspaso.md` completo antes de tocar nada.
>
> Punto de control bueno: `92351fb` (la tabla se llena al arrancar y el sistema bootea con
> `selfcheck=0`; el emisor NO está enganchado todavía).
>
> El siguiente problema está en §8: con el emisor conectado, `FEAT_DESC` sale corrupta antes de
> que el invitado ejecute nada. Antes de proponer cambios, lee el handshake core0/core1 y dime
> si rellenar 256 KB de `.bss` en `z3660_boards_init()` puede estar desbordando un timeout.
> No quiero otra imagen hasta saber eso.
