---
name: hil-contract
description: The Adafruit nRF52 Bootloader HIL contract - roster, selection, build record, battery, locks, report and recovery under agentrc's `hil` rules. Use when a change needs hardware evidence on a rig board, when a validation or debug session must take, flash, clean up or release the rig's nRF52840 DK, or when a workflow asks for "the project's HIL contract".
---

# HIL contract

`scripts/hil_test.py` holds the mechanics: admission of the build record, the lock, the J-Link and USB steps, cleanup
and the JSON report. Agents call it instead of composing J-Link, mtools or lock commands. This page is the bootloader's
contract under agentrc's `hil` skill, which is read first.

## Hosts/rosters

- One host: the ci.lan rig (`hostname` `ci`), roster `test/hil/ci.json`, the only tracked roster. A bench may keep an
  untracked `test/hil/local.json` (`.gitignore`) of the boards attached there. Start a run only on the host the
  board's probe is attached to: without that probe `install` writes nothing, yet the run still tries its restore, which
  fails too, and it exits 4 with a failed cleanup logged on that host.
- An entry: `name` the bootloader's board (`src/boards/<name>/`), `uid` the bootloader's USB serial (FICR DEVICEID as
  16 hex digits, `src/usb/usb_desc.c`), `probe` the J-Link serial registered in agentrc's board registry, which gives
  the flasher (`-device nrf52840_xxaa`) and the lock name, and once commissioned (`commissioning.md`)
  `nrf52.reentry` (`gpregret`) and `nrf52.selfUpdateBase`, the `{version, file, sha256}` of a released
  `update-<board>_bootloader-<version>_nosd.uf2`. `run` refuses an entry without them.
- The DK (`pca10056`, probe 683944004, lock `nrf52840dk`) is shared with tinyusb (`test/hil/tinyusb.json`) and the
  Adafruit nRF52 Arduino core (`test/hil/ci.json`), each taking the same lock.

## Selection

`python3 .claude/skills/build/scripts/check_build.py --select-only --base origin/master --hil-config test/hil/ci.json`
prints `hil.boards`, the roster boards a change puts under the battery, `hil.full`, and `hil.uncovered`: each board a
change reaches directly with no roster board, and for a shared change each MCU variant (nRF52832, nRF52833) no roster
board covers. Uncovered is reported pending, never passed. The battery is fixed; there is nothing else to select.

## Build

The run's firmware is the build contract's HIL record of a clean tree at HEAD:

```bash
mkdir -p cmake-build && python3 .claude/skills/build/scripts/check_build.py --board pca10056 --shared \
  --hil-config test/hil/ci.json > cmake-build/pca10056.hil.json
```

The record binds HEAD, the submodules, the roster's sha256, the agentrc identity and every artifact's sha256 of each
HIL profile (`.claude/skills/build/SKILL.md`, A HIL record). `hil_test.py` refuses a record that is not passing, dirty,
of another HEAD, submodules, roster or agentrc, whose profile is not built as this checkout defines it (options, test
key) or whose artifacts are incomplete or no longer hash as recorded, and copies the profile's artifacts into the run
dir's `<profile>/` before use; a profile other than `default` also admits the default's, which its cleanup
reinstalls. Before any hardware access it checks the merged HEX's spans: only flash and UICR NRFFW, runs at 0 (MBR),
0x1000 (SoftDevice) and the bootloader start, nothing in the app region, and NRFFW[0] pointing at the bootloader. What
the battery checks comes from the record and this checkout: the version from the image's `UF2 Bootloader <version>`
string (none in a SIGNED_FW build, which has no drive), VID, the UF2 and CDC-only PIDs and `UF2_BOARD_ID` from
`board.h`, the app start (`MBR_SIZE` plus the SoftDevice's `SD_FLASH_SIZE`) and the RAM end from the record's
SoftDevice and the MCU's linker script.

### Fork

`hil_test.py run --firmware-only` takes the build of a fork's pull request as data (agentrc's `hil` skill, Fork pull
requests): every program on the rig is this checkout's. `hil_fork.py admit` checks it first, in a process with limited
CPU time and memory, and passes on only the files the record names for the profile and the default's, each a plain file
of that profile's build dir that hashes as recorded, and the roster's `selfUpdateBase` file by the roster's own sha256.
Dropped from the checks above are the commit, cleanliness, submodules, roster and agentrc identity, none of which a
fork's record could vouch for; every other one stays. The release package must hold its manifest and the one image and
init packet that names, since `adafruit-nrfutil` opens the names in a manifest unchecked. The board's facts come from
this checkout, so a fork that changes its USB identity, SoftDevice or linker script is refused or fails a step.
`install` and `restore` never take such a build: recover a board from one of this repository.

When the run ends, whatever its result, its run dir keeps only `hil.log`, `ops` and the report, so repeated fork runs
do not fill the rig's disk; the firmware stays in the fork run's `hil-build` artifact. A run with a tool not proven
ended keeps everything, since that tool may still use the copies, and so does one killed before its end.

Admission checks the files, not what the code does: a fork's firmware runs unrestricted on the shared DK and can lock
its debug port (Recovery, a locked debug port). On the host only the kernel, confined tools and the Python FAT reader
parse what it serves over USB (Execution).

## Execution

ci.lan has no toolchain to build the record, and this contract has no remote driver, so CI (below) is the normal route
there: an agent not given a prepared ci.lan checkout, with the record, its artifacts, `lib/nrfx` and the
`selfUpdateBase` file, returns the board not-run.

On the rig, from a clean checkout at the record's HEAD (exit 2 otherwise):

```bash
python3 .claude/skills/hil-contract/scripts/hil_test.py run -b pca10056 \
  --build-record cmake-build/pca10056.hil.json --base-dir <dir> [--profile P] [--lock-wait S] [--run-root DIR] \
  test/hil/ci.json
```

`--base-dir` holds the roster's `selfUpdateBase` file, downloaded from that release; `run` refuses bytes that do not
hash as pinned and copies them into the run dir. `adafruit-nrfutil` (the farm's hil-venv), `mcopy` and util-linux
`setpriv` with landlock must be on `PATH`, on an x86-64 host: a tool that does not start confined (below) refuses the
command, exit 2, before any hardware access. `run` takes the lock itself (no pre-hold) and runs one board's battery of
one profile, `--profile` (default `default`), for up to about six minutes (`default` 3-6, `dualbank` and `signed` about
2-3 on the DK); its last stdout line is the JSON report and its exit is final. The `default` battery, each step judged
from its own evidence:

1. `install`: ERASEALL through NVMC with the CPU halted (nRF52840 errata [184]), `READY` read back, the merged HEX
   (MBR, SoftDevice, bootloader, UICR) loaded and each of its runs verified with `verifybin`, then reset.
2. `dfu`: the UF2 drive with the board's VID:PID and roster serial; `INFO_UF2.TXT` names the record's version,
   `UF2_BOARD_ID` and SoftDevice.
3. `copy`: a generated app A (vector table at the app start, a reset handler that loads A's marker word into R1 and
   counts in R0, a 4 KiB pattern from a random nonce) as UF2 with the board's family ID, written with `mcopy` and
   flushed; the drive leaves.
4. `app-ran`: no probe reset first; the drive stays away, and two register samples show thread mode, PC in the counting
   loop, R1 A's marker and R0 advancing.
5. `reenter`: GPREGRET = 0x57 written and read back, then SYSRESETREQ (a soft reset keeps GPREGRET); the drive returns
   and `CURRENT.UF2` reads back A's bytes at the app start. Forced entry, not a double reset.
6. `copy-b`, `app-ran-b`: app B, with another nonce and marker, runs, so a stale image cannot pass.
7. `double-reset`: nRESET pulses from J-Link `r0`/`r1` in a session that never connects to the target (the DK's
   interface MCU drives nRESET: DK guide, book 1602 pp14, 25). `src/main.c` enters DFU on a pin reset while it still
   waits 500 ms after the previous one, its magic word kept in RAM (nRF52840 PS v1.7 5.3.6.8: a pin reset never resets
   RAM, though its content may be corrupted; RESETREAS is cumulative, 5.3.7.11). Controls first, each leaving app B
   running: one pulse, then two 1500 ms apart; then two 150 ms apart bring the drive back, `INFO_UF2.TXT` as in `dfu`.
8. `serial`, `app-ran-c`: GPREGRET = 0x4E and SYSRESETREQ enumerate the bootloader as the CDC-only device (its PID and
   the roster serial, one tty, no drive); `adafruit-nrfutil dfu genpkg --dev-type 0x0052` packages app C and `dfu
   serial --singlebank` sends it ("Device programmed." required: it exits 0 on a failed upgrade); once the CDC device
   left, app C runs.
9. `update-base`: from the drive (re-entered through GPREGRET), the pinned release's update UF2 copied: the bootloader
   stages it at the top of the app region and the MBR copies it over itself; app C still runs, and re-entered, the
   drive names the release's version. `update`: the record's `update-*_nosd.uf2` the same way, back to the candidate's
   version, so the candidate both updates and is updated.
10. `interrupted`: an interrupted UF2 transfer. From the drive, app D, three flash pages and more (nRF52840 PS v1.7
   4.2.2: 4 kB pages), is copied only up to the first block of its third page; the drive stays, the bootloader having
   written a page only once the transfer moved past it (`src/flash_nrf5x.c`). J-Link reads the bootloader settings
   (`0xFF000`) and D's first two pages back (`verifybin`) and not its third, then resets. The outcome: bank 0 reads
   `BANK_UPDATING` (`0x00`), cleared before the first page changed (`write_block` in `src/usb/uf2/ghostfat.c`), so
   `bootloader_app_is_valid` refuses the mixed image and the drive comes back by itself, `INFO_UF2.TXT` as in `dfu`.
   A UF2 of the installed SoftDevice alone, copied next, completes and resets but leaves bank 0 so
   (`bootloader_util_app_is_incomplete`), and the drive comes back again. J-Link proves that reset, since the kernel can
   keep the USB device through it: RESETREAS `SREQ` set after the copy, then `INFO_UF2.TXT` read from the drive. All of
   RESETREAS is cleared before the copy (PS v1.7 5.3.7.11): while `RESETPIN` is still set from `double-reset`, the
   errata [136] workaround in the bootloader's `SystemInit` (`lib/nrfx/mdk/system_nrf52840.c`) clears every other bit
   at startup, `SREQ` included. Then the whole of D, copied through that drive, verifies and runs.
11. `softdevice`: a same-image transfer and validation. The record's release package (`genpkg --softdevice
   --bootloader`: the installed S140 6.1.1 and the candidate; no other SoftDevice is documented for a 6.1.1 build)
   through CDC-only serial DFU. The bootloader erases the app region to receive them; on the next boot
   `bootloader_dfu_sd_update_continue` finds both equal to the installed ones, so the MBR copies nothing, and marks
   bank 0 invalid (`DFU_UPDATE_SD_SWAPPED`), so it comes back in DFU by itself; every run of the merged HEX verifies,
   `INFO_UF2.TXT` names the candidate and SoftDevice, and app E copied through the drive runs.

The `dualbank` battery (`DUALBANK_FW=ON`, `dfu_dual_bank.c`), its cleanup reinstalling the `default` image:

1. `install`, `dfu` as above.
2. `serial`, `app-ran`, `serial-b`, `app-ran-b`: apps A, then B, through CDC-only serial DFU without `--singlebank`.
   The bootloader receives each into bank 1 (`DFU_BANK_1_REGION_START`: half the app region less
   `DFU_APP_DATA_RESERVED`, rounded down to two 4 kB pages; `0x88000` here), checks the init packet's CRC-16 and on
   activation copies bank 1 into bank 0, then resets. Once the CDC device left, J-Link verifies the app in both banks
   and bank 0 marked valid in the settings; the app runs.
3. `refused`: app C in a package whose init packet CRC-16 is flipped. The bootloader receives C into bank 1 and
   `dfu_init_postvalidate` refuses it, so it never activates: the CDC device stays (no activation reset;
   adafruit-nrfutil reports success either way), J-Link verifies C in bank 1 and B in bank 0, still marked valid,
   then resets, and B runs (README, Dual bank firmware support).
4. `interrupted`: an interrupted serial transfer. App D, about 240 KiB, is sent until adafruit-nrfutil's 12 s bound
   ends it (`CUT_AFTER`: about 6 s of erase wait and 16 s of sending at the DK's ~15 KB/s); J-Link verifies D's first
   page in bank 1 and not the start of its last, B in bank 0 still marked valid, then resets, and B runs.

The `signed` battery (`SIGNED_FW=ON` with the public key of `test/hil/signed-fw-test-key.json`, a test-only key;
`src/dfu_init.c`), its cleanup reinstalling the `default` image. The harness signs: adafruit-nrfutil's init packet
without its CRC-16, then the ECDS identifier, the image length and SHA-256, and an ECDSA P-256 signature (r || s) over
all of that, which `dfu_init_prevalidate` verifies before any data and `dfu_init_postvalidate` checks the image
against:

1. `install` as above; `dfu`: with no app and no drive in this build (`src/usb/tusb_config.h`), one CDC port on the UF2
   PID.
2. `serial`, `app-ran`: app A, signed with the test key, through CDC-only serial DFU; A runs.
3. `unsigned`, `wrong-key`, `tampered`: each first installs and runs a fresh app signed with the test key, then clears
   RESETREAS (nRF52840 PS v1.7 5.3.7.11: cumulative, a field cleared by writing 1) and sends app C unsigned, app D
   signed by a random key or app E whose image changed after signing through CDC-only serial DFU. The start packet
   erases bank 0 and marks it invalid (`dfu_single_bank.c`, `DFU_BANK_0_ERASED`), so a refused package leaves no
   app. The first two fail the signature check, which ends in `app_error_fault_handler`: a soft reset, or `BKPT`
   while a debugger left DHCSR's `C_DEBUGEN` set, which halts the core in Debug state (ARMv7-M ARM DDI 0403D C1.5,
   C1.6.2). J-Link must read RESETREAS `SREQ` (no pin reset in this battery, so errata [136] does not apply) or DHCSR
   `S_HALT`, the fresh app erased and bank 0 invalid (`0xFF`). The third passes the signature check: adafruit-nrfutil
   must exit 0 having sent the stop packet that requests validation ("Activating new firmware"), the bootloader's
   SHA-256 check fails and `dfu_image_activate` refuses, so J-Link must read neither a reset nor a halt, bank 0
   invalid and the whole received image in it (`verifybin`). Then a J-Link reset brings the bootloader back in DFU.
4. `serial-b`, `app-ran-b`: app B, signed with the test key, installs and runs.

`--fail-at STEP` fails that step on purpose, to exercise cleanup. Every tool (JLinkExe, mcopy, adafruit-nrfutil, the FAT
reader and flush) runs under agentrc's `hil_process.run_tracked` with its files in the run dir's `ops`
(`hil_process.state_dir`); one whose process tree is not proven ended stops the battery, skips the restore and its
receipt goes to the board's cleanup log, which a later restore rechecks (Recovery).

`mcopy` and `adafruit-nrfutil dfu serial` parse what the DUT serves, so every one runs confined, whoever built the
firmware (`hil_test.py` `confined`): `setpriv` sets no-new-privileges, a seccomp filter and landlock rules, then execs
the tool. It reads `/usr`, its own venv, three files of `/etc` and the run dir, writes only its device node and a
private temporary dir deleted after it, and opens no socket, SysV IPC object or POSIX queue and changes no file's mode,
owner, times or xattrs. It signals no process through the kill calls or as a descriptor's owner (`F_SETOWN`), changes no
other process's limits, priority or scheduling, and traces none outside itself. A tool its DUT took over still has its
own environment, the files above, that device's ioctls and its output in `hil.log`, and can use up CPU, memory or disk
until its bound. JLinkExe, `genpkg` (the harness's own input) and the Python FAT reader are not confined.

### CI

`.github/workflows/hil.yml` runs the batteries for a pull request from this repository (a fork's is only built) and for
a dispatch naming boards (`fail_at` for acceptance only, passed to each profile whose battery has that step; a step of
no profile fails the job). `select` runs the selector above against the merge base and reports a board pending
commissioning as uncovered; `hil-build` builds each board's HIL record, every profile, on a hosted runner with CI's
arm-gcc and the agentrc pin, downloads each board's `selfUpdateBase` release asset into `cmake-build/hil-base/`, and
uploads them with the record's artifacts; `hil-run`, on the rig's `nrf52-bootloader` runner (agentrc
`hil-farm-setup`), checks out the same commit, fetches `lib/nrfx` and the pin, and runs `run` per board and profile
(`hil_run_report.py profiles`) with `--base-dir cmake-build/hil-base` and a 30-minute lock wait each into
`$(dirname "$GITHUB_WORKSPACE")/hil-state/<run>-<attempt>/<board>/<profile>`, uploaded as `hil-run-<attempt>`; the rig
builds nothing. `pr-comment` posts the sticky `hil-report` comment (`hil_comment.py`), one table per board and profile,
only from the newest attempt of the newest run for the PR's head, judging each newest report by the report core's
shared run rules. Runs are never cancelled: a newer push waits.

For a fork's pull request `.github/workflows/hil_comment.yml`, which `workflow_run` always takes from the default
branch, starts when that run ends. `plan` finds the pull request and reads the fork's selection, of which only
commissioned boards of this roster go on (`hil_comment.py fork-plan`). `hil-run-fork` is the rig job: a default-branch
checkout running `run --firmware-only` (Build, Fork) over the fork's `hil-build` per board and profile, in the same
`hil-state`, its directory named for its own run. `hil-comment` posts the same sticky comment from that run's own
reports, never one the fork's run uploaded, names the harness commit, and lists what the pull request changes of the
harness or of the sources the facts come from, which was not used: test those from a branch of this repository.

## Reservation

- Lock helper: agentrc's `hil_lock.py` through `scripts/agentrc.py`; lock name `nrf52840dk` from the registry.
- `run` locks itself through `hil_lock.board_task` (protected; it waits out contention for `--lock-wait` seconds; no
  bypass). Under the lock, before any hardware access, the busy check (`hil_test.py` `probe_busy`: agentrc's
  `hil_flash.probe_users` on the board's J-Link) refuses the run when a process names the probe's serial in its
  command line or holds the probe's USB device (`occupiedBy`, each `{pid, cmd}`), or when it cannot tell
  (`ProbeCheckInconclusive`, e.g. a J-Link tool of another user that selects no other probe); either refusal releases
  the lock with nothing logged and is never waited out. It also names, in `occupiedBy`, each tool of an earlier run
  still running (`earlier_runs`): a receipt of an open failed cleanup that rechecks `pending`, and for a run that was
  killed (its record found left, with its `runDir`) an operation in that run dir's `ops` (`hil_process.recheck_dir`);
  and, needing no lock record or cleanup log (a killed `install` or `restore`, a failure that could not be logged),
  each `mcopy`, `adafruit-nrfutil dfu serial` or `hil_test.py fat-read|flush` on the host whose device (`-i`, `-p`,
  `--dev`, a relative one under the tool's cwd; naming none, each node it holds open) is a node of the USB device with
  the board's serial (`dut_tools`); a `hil_process.py --supervise` supervisor counts as the tool its job names, which
  it launches after its caller's hello, so a caller killed before then leaves it about to; a confined tool counts
  through its `setpriv` too, in a job or before the exec. A tool on a node gone, of no USB device or of one with no or
  another serial is not the board's, so another project's tools on a shared host do not refuse. It cannot tell, and
  refuses, when a tool's device, a device-less tool's fds or a supervisor's job cannot be read, a supervisor's tool
  names no device, or a device's USB serial cannot be read while the board is not seen at another port (it is one USB
  device), or the scan does not finish in `DUT_SCAN_BOUND` s. It scans every uid's
  processes, not only its own: the farm's runner and the admin's manual session share the board as different uids,
  so another uid's tool whose device, cwd or fds cannot be read refuses rather than being skipped. The check is
  a limited snapshot (its docstring): a GDB client attached to a server, a tool whose device node was reused by
  another device, and a child that opens the probe or the drive after the check are not seen.
- The lock ends on the run's cleanup verdict, failed before restored before clean, which its verdict collector
  (`board_task(..., verdict=)`, `give_verdict`) gives at the task's end from the battery's state. A cleanup that
  failed or was never proven (a failed restore, a tool not proven ended, an interrupt or an error outside a step once
  the board was touched) is logged in the board's cleanup log by `end_failed` with the receipts of tools not proven
  ended (exit 4).
  A passing restore, after a failed step too, marks restored the open failed cleanups the run found
  (`previousCleanupFailure`) whose receipts recheck `done` (`resolve_restored`), a killed run's once every operation in
  its run dir's `ops` rechecks `done`; the run keeps its own result (a failed step exits 1). An untouched board ends
  clean. An interrupt while the lock ends keeps that verdict and aborts the run (exit 1). Nothing holds the board
  after a run.
- One board per process: a signal that arrives as the run's board task starts ending can leave its lock held until
  the process exits (`board_task`'s limit), and the process exits right after.
- Manual sessions (commissioning, debugging) hold first, then work under the hold:

```bash
# hold returns once held (exit 0); the holder is detached
python3 ~/.claude/skills/hil/scripts/hil_lock.py hold nrf52840dk --reason <reason>
python3 .claude/skills/hil-contract/scripts/hil_test.py install|restore -b pca10056 \
  --build-record cmake-build/pca10056.hil.json --under-hold <reason> test/hil/ci.json
python3 ~/.claude/skills/hil/scripts/hil_lock.py release nrf52840dk
```

  `install` writes the candidate and checks its drive; `restore` is the cleanup below, and once it passes marks
  restored the board's open failed cleanups whose receipts recheck `done`. Release only after a `restore`
  that passed, or whose failure was logged (below).
  Each command first takes the board's session mutex (`hil_lock.session_mutex`), before it checks the hold, so a
  second command under the same hold refuses while one runs; a run's own lock (a protected record) is no hold to work
  under. Then the busy check above refuses a busy or undecidable probe or a tool of an earlier run still running. Each
  refusal exits 2 before any tool.
  Neither ever ends the hold: a failed `restore`, or a tool not proven ended, is logged in the board's cleanup log
  (`log_cleanup_failure`) and exits 4. With `failureLogged` true the caller releases the hold and reports it; otherwise
  it first logs the failure itself (`hil` Board locks).
- Cleanup (`cleanup` in the row): untouched when nothing was written; otherwise the candidate installed again and a
  benign generated app copied through it and proven running (`fixture running`). A failed step, an unexpected error
  inside a step or a failed check is restored the same way; an interrupt, a tool not proven ended or a failed restore
  leaves `unknown`, logged in the board's cleanup log with the lock released (exit 4). The board is then left with MBR,
  SoftDevice, the candidate bootloader, UICR pointing at it, and that app: tinyusb and the nRF52 Arduino core flash
  their own images over it (the core's base check rewrites MBR, SoftDevice, bootloader and settings).

## Results

`<run-root>/run-<time>-<pid>/hil_report.json` and `.md` through agentrc's report core (`hil` Reporting), body schema
`nrf52-bootloader-hil-run`; the same JSON is the last stdout line. Fields: `pass`, `exitCode`, `caveat`, `error`,
`reportPath`, `uncovered` (what the rig cannot establish, Limits), and per board `results[]`: `ran`, `pass`, `locked`
(with `recoveryBlocker`), `occupiedBy` (the busy check's users), `detail`, `previousCleanupFailure` and
`openCleanupFailures` (the board's open failed cleanups the run found, `hil_lock.failure_report`), `firmware` (version,
record, merged sha256, head), `steps[]` (`step`, `pass`, `detail`, `evidence`, `seconds`) and `cleanup` (`pass`,
`state`, `receipts`, `released`, `failureLogged` when the lock's end logged a failed cleanup, `lock` the board task's
one line on how its lock ended (`describe()`: released, the failure logged and where, its errors), `restoredNote` naming
failures kept open).

Exits: 0 pass and cleaned up; 1 a step failed, the board did not run, or it was locked; 2 refused before any hardware
access; 4 cleanup failed, logged in the board's cleanup log (`failureLogged`) and the lock released, or the lock did
not end as its verdict said (`lock`).
`scripts/hil_run_report.py`'s `verdict()` maps a row onto the `hil` verdicts: pass; fail (a step failed, cleanup
passed); not-run (locked, refused, or failed with nothing written); blocker (exit 4 or a failed cleanup, a recovery
blocker, `occupiedBy`, no report). A delegated run (`hil-operator`) adds nothing to the native report; its caller
retries a fail once per `hil` Caller rules.

## Recovery

- Exit 4, a `previousCleanupFailure`, or `hil_lock.py status` naming an open failed cleanup: the board's cleanup log
  (`/tmp/tinyusb-hil-locks/nrf52840dk.cleanup.jsonl`) keeps it and nothing holds the board, so no unlock step follows.
  The next `run` installs from an erase anyway and, once its cleanup passes, marks it restored when its receipts
  recheck `done`; to restore without a run, hold, `restore --under-hold`, release (Reservation). A failure that stays
  open (`restoredNote`) names a tool not proven ended (a killed run's: an operation in its run dir's `ops`): once no
  `JLinkExe`, `mcopy`, `adafruit-nrfutil` or `hil_test.py` child of it is left on the host, a passing `restore`
  resolves it; a tool that never ends (D state) goes to `usb-kernel-recover`. A receipt in
  another user's run dir rechecks `done` only for that user, so only that user's restore resolves it. An
  `unrecheckable` entry in a failure's logged receipts (a tool that left no receipt) never rechecks `done`, so no
  restore closes that failure: report it. A killed run's (an operation whose files are missing or unreadable) is not
  logged but rebuilt from its `ops` as each command starts, so a later passing `restore` closes the failure if every
  operation there then rechecks `done`; report one that stays open. Closing either with `hil_lock.py resolve nrf52840dk
  <failure-id> --reason TEXT` (`hil`, Board locks) is the human's.
- `usb-kernel-recover`: a dispatch reaches rung 1 only, a reset of the DK through its own probe. This contract performs
  no rig-wide operation (a hub-port or root-port cycle, a hub reconfigure, a controller rebind); what rung 1 does not
  clear is the human's.
- `recoveryBlocker`: an older helper's cleanup holder still holds the lock (`hil_lock.py status` shows `role:
  cleanup-holder` and its pid) and never frees on its own. Once no tool of its run is left on the host, a
  separate `hil-operator` recovery dispatch (`hil` Board locks) carrying the failed run's report, or the
  human, runs, with that run's record or one rebuilt on a known-good clean HEAD:

  ```bash
  python3 .claude/skills/hil-contract/scripts/hil_test.py restore -b pca10056 --build-record <record> \
    --recover-holder <pid> test/hil/ci.json
  ```

  It proves `<pid>` is the board's live cleanup holder, restores under it, and only after the restore passed ends the
  holder by its token (`recovered.released`). A failed restore (exit 4) is logged and leaves the holder: the board goes
  to the human. A dead holder's record on a free lock needs nothing: the next taker logs it as a failed cleanup.
- `occupiedBy`: the busy check found a process using the board's probe (its `pid` and `cmd`); nothing was touched or
  logged. Never kill it: find whose it is (`ps -o user,pid,args -p <pid>`) and retry once it ended. A refusal naming
  `ProbeCheckInconclusive` says what the check could not read.
- A J-Link that no longer connects: agentrc's `usb-kernel-recover` with the registry's `flasher_recover`
  (openocd `nrf52.cfg`). An APPROTECT recover is never automatic.
- A locked debug port: firmware can write UICR.APPROTECT, and from the next reset access port protection blocks the
  debugger from every CPU register and memory address (nRF52840 PS v1.7 4.8.2), so `install` and `restore` cannot
  reach the CPU and exit 4. The board goes to the human: a CTRL-AP ERASEALL, which erases flash, UICR and RAM, reopens
  the port (no command for it is demonstrated on the rig yet), then a passing `restore` of a build of this repository.
  With the watchdog enabled that erase can fail and is tried again; with a watchdog timeout under 1 ms the loss may be
  permanent (errata [176]).
- A UF2 drive that never enumerates after a passing `install`: check the DK's nRF USB cable (J3) and the hub port;
  `usb-kernel-recover`.

## Limits

- Covered: the nRF52840 with S140 6.1.1 on the DK, UF2 DFU end to end, GPREGRET entry (UF2 and CDC-only) and
  readback, a double reset on the reset pin, CDC serial DFU of an app, bootloader self-update from the pinned release
  and back, an interrupted UF2 transfer (the bootloader stays in DFU), a same-image SoftDevice and
  bootloader transfer and validation through the release package; on a dual-bank build an app's serial DFU, a refused
  and an interrupted one; on a SIGNED_FW build a signed app and the refusal of unsigned, wrong-key and tampered
  packages. Uncovered, named pending in every report that needs them: nRF52832 (serial DFU only, no USB), nRF52833,
  BLE OTA, another SoftDevice version than the build's, copying a different SoftDevice or bootloader through serial
  DFU, and a SoftDevice or bootloader update on a dual-bank or SIGNED_FW build.
- `INFO_UF2.TXT` is checked by its lines, not the drive's other files; `CURRENT.UF2` only over the app's span.
- Known intermittent, cause unknown (#418): a UF2 copy step fails with `flush failed`, `errno` `ENOMEDIUM`. Judge and
  retry it like any other failure (Results); the caller's report names #418.
- Commissioning: `commissioning.md`.
