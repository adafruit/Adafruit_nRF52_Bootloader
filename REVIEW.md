# Review policy

pr-review reads this file from the PR's base branch, never the PR's own copy.

## Dimensions

- correctness: logic, error and edge paths, state machines, resource lifetime; UF2, MSC and DFU input bounds
- flash and boot safety: erase and write ranges, MBR, SoftDevice and bootloader protection, update integrity,
  application validation and handoff
- concurrency: interrupt and thread safety, shared state, ordering, reentrancy
- hardware conformance: register use against the nRF52 product specifications and errata through the read-doc skill,
  a missing erratum workaround included
- API, compatibility and conventions: board definitions and build options, compatibility with released bootloaders
  and update packages, docs kept in step, the repository's conventions with `.clang-format` and each file's own line
  endings kept

## What counts as a defect

- An erase or write that can reach the MBR, bootloader, SoftDevice or UICR outside a validated update.
- An application start address inconsistent with the installed image layout, the supported no-SoftDevice path
  included.
- A UF2 block written to flash before its magic, flags, family ID and address range are checked.
- A DFU image (serial or BLE) activated before its init packet and size are checked, along with its CRC (without
  `SIGNED_FW`) or its init-packet signature, image length and SHA-256 hash (with `SIGNED_FW`).
- Code that behaves correctly for only some `MCU_VARIANT` (nrf52, nrf52833, nrf52840), such as shared code that
  depends on the USB stack, which the nrf52 build leaves out.
- A value repeated across a board's files (MCU variant, USB VID/PID, flash and RAM size, UF2 family or board ID) that
  disagrees between them; USB fields apply only to USB-capable variants.
- A USB VID/PID value the PR introduces (not one a move or rename carries over) that is not allocated to its board: on
  Adafruit's VID `0x239A`, a `USB_DESC_UF2_PID` other than the board's bootloader row (the UF2 one if it has two) in
  `Production/usb_vid_pid.csv` of MBAdafruitBoards (`~/code/adafruit/MBAdafruitBoards`), and on any VID, a UF2 or
  CDC-only VID/PID pair that another board uses or that file allocates to another board; boards marked
  `// Shared VID/PID with ...` are legacy, not a template.
- A linker MEMORY region that does not fit its MCU, overlaps another or disagrees with its counterpart define, if any,
  in `dfu_types.h`.
- A moved NOINIT, double-reset, MBR parameter or bootloader settings location.
- A `board.cmake` override not guarded with `if (NOT DEFINED <VAR>)`, so a `-D` on the command line no longer wins.
- Not a defect: vendor SDK code that keeps its upstream style; a modified vendor file is otherwise reviewed like local
  code.

## Evidence

Every finding names `file:line` and a concrete trigger, the inputs or state that reach it, with its consequence.
A hardware claim cites the document and section read through `read-doc`; a lookup that could not run is pending.
A finding with no reproducible path, or a hardware claim no document confirms, is reported as a question, not a
defect.

## Leave to CI

Do not repeat what CI and pre-commit already report (build, test and HIL failures); a cause you verified independently
is still a finding. Report what they cannot see: what the HIL contract's Limits leave uncovered, a check that compiles
but is wrong, and register use against the documents.

## Limits

- nits: 5
