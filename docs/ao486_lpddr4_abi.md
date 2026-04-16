# ao486 LPDDR4 ABI

This document defines the local scaffold ABI for the future `ao486` memory
frontend and future core-side memory service on RetroDE.

## Direction

- Main system RAM should live in HPS LPDDR4, not the external FPGA SDRAM.
- The existing platform already includes the FPGA-to-HPS SDRAM path through
  `ext_hps_f2sdram_master`.
- The HPS loader owns allocation and staging of a physically contiguous LPDDR
  arena.
- The FPGA core will later consume the descriptor table exported by
  `ao486_hps_bridge` and translate x86 physical memory accesses into that
  arena.

## ABI version

- `ABI_VERSION = 0x00000202`

Version `0x00000202` adds memory-service status and counters alongside the
frontend-status registers for the local LPDDR memory scaffold.

## Register map

Identity / control:

- `0x000` `CORE_ID`
- `0x004` `ABI_VERSION`
- `0x008` `CORE_STATUS`
- `0x00C` `CORE_CAPS`
- `0x010` `CORE_CTRL`
- `0x020` `CFG0`
- `0x024` `CFG1`

Status:

- `0x060` video / HDMI status
- `0x064` config echo
- `0x068` LPDDR flags echo
- `0x06C` memory frontend status
- `0x070` memory service status
- `0x074` memory service request count
- `0x078` memory service completion count
- `0x07C` memory service error count

LPDDR descriptors:

- `0x080` `LPDDR_BASE_LO`
- `0x084` `LPDDR_BASE_HI`
- `0x088` `LPDDR_SIZE`
- `0x090` `LOWMEM_OFFSET`
- `0x094` `LOWMEM_SIZE`
- `0x098` `HIMEM_OFFSET`
- `0x09C` `HIMEM_SIZE`
- `0x0A0` `BIOS_OFFSET`
- `0x0A4` `BIOS_SIZE`
- `0x0A8` `VGABIOS_OFFSET`
- `0x0AC` `VGABIOS_SIZE`
- `0x0B0` `BOOTBLOB_OFFSET`
- `0x0B4` `BOOTBLOB_SIZE`

Resolved absolute addresses / status:

- `0x0C0` `LOWMEM_ABS_LO`
- `0x0C4` `LOWMEM_ABS_HI`
- `0x0C8` `HIMEM_ABS_LO`
- `0x0CC` `HIMEM_ABS_HI`
- `0x0D0` `BIOS_ABS_LO`
- `0x0D4` `BIOS_ABS_HI`
- `0x0D8` `VGABIOS_ABS_LO`
- `0x0DC` `VGABIOS_ABS_HI`
- `0x0E0` `BOOTBLOB_ABS_LO`
- `0x0E4` `BOOTBLOB_ABS_HI`
- `0x0E8` `MEM_ERROR`

Diagnostics:

- `0x300` frame counter
- `0x304` audio counter
- `0x308` memory frontend status mirror
- `0x30C` memory frontend error mirror
- `0x310` memory service status mirror
- `0x314` memory service request count mirror
- `0x318` memory service completion count mirror
- `0x31C` memory service error count mirror

## Semantics

`LPDDR_BASE`:

- Physical base address of the reserved LPDDR arena allocated by the HPS side.

`*_OFFSET`:

- Byte offset from `LPDDR_BASE`.

`*_SIZE`:

- Byte size of the region.

`LOWMEM`:

- Conventional RAM backing x86 physical addresses `0x00000000-0x0009FFFF`.

`HIMEM`:

- Extended RAM backing x86 physical addresses starting at `0x00100000`.

`BIOS`:

- Raw system BIOS blob staged by the HPS loader.
- The future ao486 wrapper may mirror or copy portions into the x86 reset /
  BIOS address space as needed.

`VGABIOS`:

- Optional VGA BIOS blob.

`BOOTBLOB`:

- Reserved generic payload slot for early experiments such as setup data,
  firmware tables, or boot helper images.

## CFG1 bits

- Bit 0: `LPDDR_ENABLE`
- Bit 1: `LAYOUT_VALID`
- Bit 2: `BIOS_PRESENT`
- Bit 3: `VGABIOS_PRESENT`
- Bit 4: `BOOTBLOB_PRESENT`

## Memory frontend status

`MEM_STATUS` bit assignment:

- Bit 0: LPDDR mode enabled
- Bit 1: lowmem descriptor valid
- Bit 2: himem descriptor valid
- Bit 3: BIOS descriptor valid
- Bit 4: VGA BIOS descriptor valid
- Bit 5: bootblob descriptor valid
- Bit 6: any descriptor overlap detected
- Bit 7: descriptor set accepted
- Bit 8: frontend ready
- Bit 9: shared LPDDR bridge exported to local RTL
- Bit 10: lowmem region present
- Bit 11: himem region present
- Bit 12: BIOS present
- Bit 13: VGA BIOS present
- Bit 14: bootblob present

At the moment bit 9 stays `0` because the shared `qsys_top` keeps the actual
FPGA-to-HPS SDRAM path internal.

Bit 7 ignores the bridge-export condition. It reports that the descriptor set
itself is internally valid even if live SDRAM service is still unavailable.

`MEM_ERROR` bit assignment:

- Bit 0: layout marked invalid
- Bit 1: arena base is zero
- Bit 2: arena size is zero
- Bit 3: lowmem descriptor invalid
- Bit 4: himem descriptor invalid
- Bit 5: BIOS descriptor invalid
- Bit 6: VGA BIOS descriptor invalid
- Bit 7: bootblob descriptor invalid
- Bit 8: descriptor overlap detected
- Bit 9: LPDDR bridge not yet exported to local RTL

## Memory service status

`MEM_SERVICE_STATUS` bit assignment:

- Bit 0: descriptor set accepted by `ao486_memory_frontend`
- Bit 1: memory frontend ready
- Bit 2: shared LPDDR bridge exported to local RTL
- Bit 3: memory service ready for real traffic
- Bit 4: last completed response returned an error
- Bit 5: current request carries non-zero write data
- Bit 6: current request carries a non-zero address
- Bit 7: current request is a write
- Bit 8: current request carries any byte enables
- Bit 9: request valid
- Bit 10: response ready
- Bit 11: response valid

At the moment bit 2 stays `0`, so bit 3 also stays `0`. The request,
completion, and error counters remain mainly as bring-up instrumentation until
the future ao486 wrapper starts driving this service boundary.

## Recommended first layout

For the first real ao486 integration:

- `LOWMEM_OFFSET = 0x00000000`
- `LOWMEM_SIZE   = 0x000A0000`
- `HIMEM_OFFSET  = 0x00100000`
- `HIMEM_SIZE    = arena_size - 0x00100000`

This preserves the classic PC low-memory hole:

- `0x000A0000-0x000BFFFF` VGA / legacy video aperture
- `0x000C0000-0x000FFFFF` ROM / option ROM / chipset hole

The BIOS and VGA BIOS payload blobs may live anywhere in the LPDDR arena. They
do not need to be physically stored at their eventual x86-visible addresses.

## Next RTL step

The next non-placeholder RTL step should expose the shared LPDDR bridge from
Platform Designer so `ao486_memory_service` can be upgraded from a status stub
into the real transport block that:

- Masters the FPGA-to-HPS SDRAM path
- Consumes this descriptor table
- Services RAM fetch/store traffic from the future ao486 wrapper
- Handles the conventional-memory hole and BIOS/VGA BIOS alias windows
