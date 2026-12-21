# SDK inventory: where each series came from, and what we changed

State of `main` at `4fcf972` (2026-10-12), surveyed 2026-12-05.

## How the versions were found

* **Exact file matching.** Each series was compared with every release in WCH's
  own GitHub mirror (`github.com/openwch/<chip>`, folder `EVT/EXAM/SRC`, plus
  the `User/` folders for `*_conf.h` and `system_*`). Files were compared by git
  blob id in LF and CRLF form, so only byte-identical content counts. For every
  series one release matched clearly more files than any other.
* **Version macros.** The CH32 headers carry `__<CHIP>_STDPERIPH_VERSION_MAIN/SUB`.
  Where present they agree with the matched release in every case.
* **No GitHub history:** CH32V205 and CH573 were compared with the templates in
  MounRiver Studio 3 (SDK template set v2.14) and with the file headers.
* **Current release** is what WCH's download page reports today
  (`api1.wch.cn/api/official/website/common/relationFiles?fileName=<NAME>_ZIP.html`).
  WCH only offers the current release for download; older ones exist only in
  the openwch history.

## Versions

| Series | Upstream package | Our release | Matched in | Files identical | Current release (download page) |
|---|---|---|---|---|---|
| ch32v00x | CH32V003EVT.ZIP | **V2.1** (macro 2.1) | openwch/ch32v003 `5fe0140` | 36/41 | 2.2 (2026-10-17) |
| ch32v00Xx | CH32V006EVT.ZIP | **V1.4** (macro 1.4) | openwch/ch32v002_004_005_006_007 `9c431b5` | 37/41 | 1.72 (2026-11-17) |
| ch32v10x | CH32V103EVT.ZIP | **V2.7** (macro 2.7) | openwch/ch32v103 `2e17b2a` | 43/49 | 2.8 (2026-10-19) |
| ch32v20x | CH32V20xEVT.ZIP | **V2.2** (macro 2.2) | openwch/ch32v20x `961943f` | 45/52 | 2.52 (2026-11-17) |
| ch32v205 | CH32V205EVT.ZIP | **V1.1** (macro 1.1) | MRS template (newer, 1.5) | 45/56 vs MRS | 1.52 (2026-11-17) |
| ch32v30x | CH32V307EVT.ZIP | **V2.8** (macro 2.8) | openwch/ch32v307 `472d8fd` | 57/63 | 3.22 (2026-11-17) |
| ch32x035 | CH32X035EVT.ZIP | **V1.9** | openwch/ch32x035 `844883a` | 41/46 | 2.32 (2026-11-17) |
| ch32l10x | CH32L103EVT.ZIP | **V1.9** (macro 1.9) | openwch/ch32l103 `d55758e` | 46/52 | 2.22 (2026-11-17) |
| ch32h417 | CH32H417EVT.ZIP | **V1.4** (macro 1.4) | openwch/ch32h417 `3924a05` | 85/91 | 1.81 (2026-11-17) |
| ch32v4x7 | CH32V407EVT.ZIP | **V1.2** (macro 1.2) | openwch/ch32v407_ch32v467 `c38e746` | 64/68 | 1.52 (2026-11-17) |
| ch32x3x5 | CH32X315EVT.ZIP | **V1.1** (macro 1.1) | openwch/ch32x315 `31fd9f3` | 41/45 | 1.22 (2026-11-17) |
| ch641 | CH641EVT.ZIP | **V1.4** (macro 1.4) | openwch/ch641 `fcec5d1` | 33/36 | 1.5 (2026-10-17) |
| ch643 | CH643EVT.ZIP | **V1.9** | openwch/ch643 `4abba06` | 42/46 | 2.3 (2026-11-06) |
| ch56x | CH569EVT.ZIP | **2024-02-01 snapshot** (after "update 1.7") | openwch/ch569 `d434026` | 31/33 | 2.0 (2026-10-30) |
| ch572 | CH572EVT.ZIP | **v1.3** | openwch/ch570 `1e34c94` | 35/35 | 1.5 (2026-10-17) |
| ch57x | CH573EVT.ZIP | **before 2022** (headers V1.2, 2021/11/17, Apache-2.0) | no history available | 1/38 vs MRS | 2.6 (2025-04-17) |
| ch58x | CH583EVT.ZIP | **v2.1** | openwch/ch583 `8c44e4d` | 43/44 | 2.4 (2025-08-14) |
| ch585 | CH585EVT.ZIP | **v1.6** | openwch/ch585 `3ce6015` | 41/42 | 1.9 (2026-11-17) |
| ch59x | CH592EVT.ZIP | **v1.4** | openwch/ch592 `e843f18` | 41/42 | 1.9 (2026-10-17) |

### Updates since the survey

All series with history in WCH's GitHub mirror were moved to its latest
release with `tools/wch_sdk.py update` (`vendor/manifest.json` has the commits):

| Series | Was | Now | Notes |
|---|---|---|---|
| ch32v00x | V2.1 | V2.2 | |
| ch32v00Xx | V1.4 | V1.6 | |
| ch32v10x | V2.7 | V2.8 | WCH closed `extern "C"` in `ch32v10x_misc.h`; our patch dropped |
| ch32v20x | V2.2 | V2.5 | comment-only patch dropped |
| ch32v30x | V2.8 | V3.2 | WCH closed the `RB_DVP_*` macros; our patch dropped |
| ch32x035 | V1.9 | V2.2 | |
| ch32l10x | V1.9 | V2.1 | |
| ch32h417 | V1.4 | V1.8 | |
| ch32v4x7 | V1.2 | V1.5 | |
| ch32x3x5 | V1.1 | V1.2 | |
| ch641 | V1.4 | V1.5 | |
| ch643 | V1.9 | V2.2 | |
| ch572 | v1.3 | v1.5 | WCH replaced `libISP572.a`/`ISP572.h` with source (`CH57x_flash.c`); the platform links an ISP library only if present |
| ch58x | v2.1 | v2.4 | startup moved from v1.2 to v2.4 (WCH added flash setup to it); our hooks re-applied |
| ch585 | v1.6 | v1.9 | startup moved from v1.4 |
| ch59x | v1.4 | v1.9 | startup moved from v1.2 |

No file is held back at an older release any more. Not updated: ch56x
(the GitHub mirror has nothing newer; WCH's site has 2.0), ch57x and
ch32v205 (no history; newer releases only on WCH's site and in MounRiver).
The GitHub mirror is sometimes behind the download page (e.g. CH32V20x 2.52).

Download pages: `https://www.wch.cn/downloads/<NAME>_ZIP.html` and
`https://www.wch-ic.com/downloads/<NAME>_ZIP.html`, with `<NAME>` from the
"Upstream package" column (e.g. `CH32V003EVT_ZIP.html`).

**Licence change.** Older WCH files (our CH57x and the stale CH56x/CH58x startup
files) say `SPDX-License-Identifier: Apache-2.0`. Newer ones replace it with
"This software (modified or not) and binary are used for microcontroller
manufactured by Nanjing Qinheng Microelectronics." Updating those files changes
their licence terms, not only their code.

## What we changed, by kind

Every file that differs from its release is accounted for below. "Commit" is
the commit in this repository that made the change.

### 1. RTOS hooks in the startup files

The RTOS ports need different interrupt and privilege setup than bare metal,
and RT-Thread starts at its own `entry` instead of `main`. The startup files
switch on `__PIO_BUILD_FREERTOS__`, `__PIO_BUILD_HARMONY_LITEOS__`,
`__PIO_BUILD_RT_THREAD__` and `__PIO_BUILD_TENCENT_OS__` (set by the platform's
RTOS builders):

* `INTSYSCR` (CSR `0x804`): hardware stack and nesting for the RTOS context switch.
* `mstatus`: keep machine mode (MPP) so the ports' CSR instructions work, FPU
  on where there is one, interrupts off until the scheduler starts.
* RT-Thread: `mepc` = `entry`, which calls `main` later.

Files: ch32v10x, ch32v20x (D6, D8, D8W), ch32v30x (D8, D8C), ch32x035,
ch32l103, ch32v4x7, ch32x3x5, ch643, ch585, ch58x (FreeRTOS and RT-Thread only),
ch32v00Xx (FreeRTOS only).
Commits: `58c9191`, `4194309`, `afed32f`, `339cfc7`, `307882b`, `4ca1874`,
`6772fdb`, `25bd981` (`csrs` → `csrw mstatus` on D8/D8W), `70b3822`,
`06b3e57`, `eff5c89`, `55b8ddf`.

FreeRTOS, RT-Thread and LiteOS bring WCH's **own** RTOS startup files for
CH58x, CH585 and CH59x (in their packages), and the platform does not build
the SDK's startup file for them. LiteOS on these chips needs WCH's file: it
holds the interrupt dispatcher (`unified_interrupt_entry`).

### 2. C++ constructors

With `__PIO_CPP_SUPPORT__` (on by default) the startup file calls
`__libc_init_array`, and with `__PIO_CPP_CALL_FINI__` registers
`__libc_fini_array` with `atexit`. `CPP_Support/cpp_support.c` provides weak
`_init`/`_fini`. Commits: `6932c4d`, `9071e03` (CH58x), `366d3e9` (V4x7, X3x5).

It was missing on h417 (v3f and v5f), v00Xx, ch56x, ch572, ch57x, ch59x, ch641
and ch643, where global C++ objects were never constructed. Added there too
(patches "Startup: call C++ constructors"), so every series now does it.

### 3. `*_conf.h`: no unconditional `*_it.h`

WCH's `<series>_conf.h` ends with `#include "<series>_it.h"`, a header that
lives in the *example project* and itself includes `debug.h`. We remove it
from every CH32 `conf.h` and include the project's `ch32v_it.h` or
`<series>_it.h` only for RT-Thread (`__PIO_BUILD_RT_THREAD__`) or on request
(`__PIO_INCLUDE_IT_H__`, V20x only). Commits: `afed32f`, `2a36164`, `1862f88`,
`22fd326`, `06b3e57`, `55b8ddf`, and the import commits of the other series.

Other `conf.h` changes:

* ch32v30x: also includes `ch32v30x_eth.h` (`887cd3e`).
* ch32x035: leaves out `ch32x035_usbpd.h` under LiteOS, which does not compile with it (`82b481e`).
* ch32v205: declares `extern TS_Val`, `extern CHIPID` (see 4).
* ch32h417, ch643: include the project's interrupt header only for RT-Thread,
  like the others (patches "conf.h: the project's interrupt header for
  RT-Thread"). Our first H417 version included `debug.h` instead, which made
  the debug code mandatory on H417.

### 4. Keeping `debug.c`/`debug.h` optional

`board_build.use_builtin_debug_code = no` leaves out `Debug/<series>`
entirely, but several drivers reach into it:

* ch32l10x: the trim globals `OPA_Trim`, `ADC_Trim`, `TS_Val`, `CHIPID` are
  declared in WCH's `debug.h` but used by ADC, OPA and DBGMCU. Declared in the
  drivers instead (`d059552`, `3abaa29`, `f17f8ef`).
* ch32v205: same globals, declared in `conf.h`.
* `*_pwr.c` calls `Delay_Init`/`Delay_Us` from `debug.c`; ch32v10x's USB host
  driver calls `Delay_Ms`/`Delay_Us`, and WCH's ch32v10x USB drivers include
  `debug.h`. All of them declare the functions locally instead (ch32x035 since
  `ce988d6`, ch32v10x and ch643 since this overhaul; before, they included
  `debug.h` and still failed).
* ch32h417's ECDC and SERDES drivers used `NULL` that only `debug.h`'s
  `stdio.h` provided; they include `stddef.h` now.
* Verified: every CH32 series builds with `use_builtin_debug_code = no`.
* Still open: LiteOS on V4x7 and X3x5 includes `debug.h` directly (in the RTOS
  package, not here).

### 5. Clock default moved to the build system

Every CH32 `system_*.c` has WCH's default `SYSCLK_*` define commented out;
the platform passes the clock as a define instead (`61a7ad8`, and in the
import commits of V205, V4x7, X3x5 and H417). The exception is H417 V5F, whose
`system_ch32h417.c` is unchanged.

### 6. Fixes to WCH bugs

| Series | File | Fix | Commit |
|---|---|---|---|
| ch32h417 | `ch32h417_ecdc.h` | ECB/CTR enum values were swapped | `5e8ed2b` |
| ch32h417 | `system_ch32h417.c` (V3F) | `#elif defined SYSCLK_480_…` typo for `SYSCLK_480M_…`, so the 480 MHz setting could never be chosen | `50a7766` (import) |
| ch32v00x | `core_riscv.c` | `WFE()` used `a0` without telling the compiler; broke under LTO | `b1a9f0d` |
| ch32v30x | `ch32v30x.h` | six `RB_DVP_*` macros missing their closing `)`; fixed by WCH in V3.2 | (in an import) |
| ch57x | `CH57x_clk.h` | `monthLength()` macro arguments not parenthesised | `f81070e` |
| ch57x | `CH57x_usbhostBase.c` | `int8_t *` casts that do not match the function | `454dde4` |
| ch56x | `core_riscv.h` | `#include "CH56xSFR.H"` fails on case-sensitive file systems | `a0fa948` |
| ch32v10x | `ch32v10x_misc.h` | `extern "C" {` never closed; fixed by WCH in V2.8 | `79997bd`, `88e3192` |
| ch32h417 | `ch32h417_ecdc.c`, `ch32h417_serdes.c` | use `NULL` without including `stddef.h` | this overhaul |
| ch32l10x | `ch32l103_usb.h` | `extern "C" {` opened twice; fixed by WCH since, no patch any more | `621a743` |

### 7. Unrecorded or accidental differences

* ch32v30x `ch32v30x.h` had fallback variant `CH32V30x_D8` instead of WCH's
  `CH32V30x_D8C`, ch32v00Xx `ch32v00X.h` `CH32V002` instead of `CH32V006`
  (harmless: inside WCH's `#if !defined(...)`, boards always pass the variant).
  Both back to WCH's.
* ch32v20x `ch32v20x.h`: comment only.
* ch59x startup: comments converted from GBK to UTF-8. All files are now
  UTF-8 with LF line endings (WCH ships GBK and CRLF); that is done on import,
  not as a patch.

### 8. Files left at an older release than the rest of their series

Startup files were kept back when their series was updated, presumably to
keep the patches above. `vendor/manifest.json` records each of them with the
release it really is, so its patch shows only our change:

| Series | Rest of series | Startup file is WCH's |
|---|---|---|
| ch32v10x | V2.7 | V2.4 |
| ch32v20x (D6, D8, D8W) | V2.2 | V2.0 |
| ch32l10x | V1.9 | V1.6 |
| ch32x035 | V1.9 | V1.6 |
| ch56x | 2024-02-01 | 2022-03-18 (identical, no patch) |
| ch58x | v2.1 | v1.2 (2022); magic word `0xF5F9BDA9` vs `0xF3F9BDA9` today |
| ch59x | v1.4 | v1.2 (identical since). Our copy was from before v1.2, with `csrs mstatus`; now WCH's `csrw` |
| ch585 | v1.6 | v1.4 |

### 9. Debugger hooks

* ch32h417 V3F startup: global label `_ram_code_loaded` right after
  `call _load_base`, which copies `.highcode` (`main` and almost all code),
  `.data` and `.bss` into RAM. WCH's OpenOCD writes every breakpoint in RAM as
  an `ebreak` into memory, so the copy overwrote breakpoints set before it.
  The platform's debug session runs to this label (in flash, where a
  hardware breakpoint works) before it sets breakpoints (patch "Startup:
  label the end of the V3F's RAM code copy").

## Where the patches are now

Each change above is a file in `patches/<series>/` whose message is the
reason; `docs/MAINTAINING.md` explains the tags, the manifest and the tool.

## Linker scripts (`platformio/ldscripts`)

Every series except the CH32H41x uses `Link.tpl`, a bottle `SimpleTemplate`
(bottle is a PlatformIO dependency). The platform renders it with the memory
from the board's `upload` section and the switches of each series
(`LD_LAYOUTS` in the platform's `builder/frameworks/noneos_sdk.py`). Each layout reproduces WCH's own linker
script for that family; rendered with the old sizes, each is identical to the
fixed script it replaced, except that `__freertos_irq_stack_top` is always a
`PROVIDE` (the CH32 scripts assigned it outright; nothing defines it, so the
value is the same, and it only enters the ELF when FreeRTOS references it).
The CH32V4x7 layout adds the RTOS symbols its FreeRTOS and RT-Thread ports
need.

Board keys (`upload`), one pair per real memory:

| Key | Meaning |
|---|---|
| `offset_address`, `maximum_size` | CodeFlash (CH5xx DataFlash and bootloader are not part of it) |
| `ram_offset_address`, `maximum_ram_size` | RAM; origin `0x20000000` unless given (CH57x: `0x20003800`) |
| `ram_reserved_size` | bytes at the start of RAM the program must not use (CH32V4x7: 1K for the vector stack push) |
| `ramx_offset_address`, `maximum_ramx_size` | CH56x RAMX, for `.dmadata` |

Fixed along the way: CH584 has 96K RAM (it was linked as 128K); CH570 used
the CH573's script (RAM at `0x20003800`, 18K) instead of its own 12K at
`0x20000000`; CH32V4x7 used the generic CH32 template without WCH's 1K
reservation; CH5xx `maximum_size` included DataFlash.

The CH32H41x keeps `Link_CH32H417_v3f.ld` and `Link_CH32H417_v5f.ld`: both
cores share flash and SRAM and the V5F has ITCM/DTCM, unlike every other chip.
