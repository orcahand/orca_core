# TI bring-up review handoff

This branch preserves the TI work developed from commit
`23aead93170dd453b554c13a42d639a230109fa2` (`pycom-latest`).
The bench procedure and dated results are in [README.md](README.md).

## Branch relationship

When preparing this handoff on December 1, 2026, GitHub main was at
`85f9227ca0df69203dc15b102f94db9039fdf488`. It contains two additional commits,
`19724c3` (`working version`) and `85f9227` (`fixed addresses`), that edit the
same motor CLI. This branch preserves our earlier checkout and its changes.
Review those two commits alongside this branch before deciding how to integrate
the work.

The initial push was rejected with HTTP 403 because the authenticated account,
`PL1211`, lacks write access to `chhudson1855/orca_TI`. The local branch is
committed. A verified portable copy is saved at
`build/ti-review-2026-12-01.bundle`. To import it into another clone that contains
the original base commit, give Git the path to that bundle.

```powershell
git fetch 'C:\path\to\ti-review-2026-12-01.bundle' refs/heads/codex/ti-bringup-review-2026-12-01:refs/heads/codex/ti-bringup-review-2026-12-01
```

```powershell
git diff 23aead93170dd453b554c13a42d639a230109fa2...codex/ti-bringup-review-2026-12-01 -- scripts/superomegatests tests
git diff 23aead93170dd453b554c13a42d639a230109fa2..85f9227ca0df69203dc15b102f94db9039fdf488 -- scripts/superomegatests
```

## Changes to inspect

- `DSSClient.py` reads complete newline-delimited JSON replies and detects EOF.
- The motor CLI uses the TI scalar write protocol, checks server errors, verifies
  the executable against target memory, and resolves motor field addresses and
  sizes from symbols. It captures writable settings, requests a stop on exit,
  and restores the other settings. `--resume` explicitly resumes CPU1.
- `start_ti_server.ps1` prepares two-pin cJTAG, starts the CCS 12.8.1 DSS server
  in the background, and stops its own launcher. `ti_server.js` exposes both
  cores on loopback and adds inspection, symbol resolution and RAM-entry helpers.
- `check_ti.py` inspects CPU1 and optionally verifies an executable before
  sampling motor fields.
- `ram_test/build_ram.py` extracts the saved firmware sources, patches CPU1's
  startup gate and memory ownership, removes flash configuration, and compiles
  both cores with the installed TI compiler. `motor_ram.cmd` assigns code and
  data to each core's RAM.
- `ram_test/check_images.py` validates executable hashes, entry points and ELF
  load/run ranges. `bench_ram.py stage` uploads checked initialized segments,
  waits for CPU1 to assign CPU2's RAM, then uploads CPU2. `controls` releases
  startup, waits for calibration and initialization, and opens the existing CLI.
- The `ti_motor` package provides typed M1 reads and writes, position and velocity
  helpers, and a context manager that keeps both debug connections open for
  the staged RAM session. The prompt and `python -m ti_motor` call the same API.
  Position comes from encoder feedback. Firmware position targeting is pending.

## Evidence and limits

The XDS110 communicated with CPU1. A previous session wrote a known pattern to
scratch RAM at `0x700`, read it back, restored the original word and verified the
restore. On the latest connection CPU1 was halted at `0x3FEAA2`. Both available
CPU1 program versions failed verification at program address `0x080001`.
The downloaded archive copies contain the same older CPU1 executable.

Both flash-linked programs and both RAM programs compiled offline. All 18
targeted tests pass. Both RAM images passed load-range and hash checks.
Their transfer chunks were reconstructed and compared byte for byte with the
executables. A one-off compile check confirmed the CLI's 43 field expressions
and widths against the prepared CPU1 source.

On December 1, both RAM images uploaded and verified on target. CPU2 boot,
runtime resolution of all 43 M1 fields, calibration and initialization on both
cores succeeded. M1 reported 23.97 V, a 0.3 A limit, advancing interrupts and
zero faults. The 15 Hz reference wrote and read back correctly. A brief enabled
run moved the encoder from 2,927 to 17,798, and the operator confirmed visible
motion. Reported speed during startup was about -4.40 Hz. Both run request and
active flag read back as zero after the stop command, with speed about -0.059 Hz.

A later read failed with JTAG error -1135. The probe remained visible over USB,
but further memory access and final settings restoration failed. The server was
stopped and the operator switched off the bench supply with USB left connected.
A read-only recovery attempt in that state failed with IcePick error -2131.
The server was stopped again. Recovery with board logic powered remains pending.
Steady 15 Hz tracking, direction and recovery after this link failure remain
unverified. The flash-linked builds have never been loaded. The RAM path was
selected to respect the user's instruction to preserve flash.

A subsequent operator run stopped after about half a second without an operator
stop command. CPU2 JTAG error -1135 preceded failed CPU1 memory access. The
correct active-flag read and cleanup stop write both failed. The operator
confirmed motor supply off. Physical stop causality remains undetermined.
The CLI now treats target-write failures as fatal and preserves the first
exception through a failed stop/restore attempt. Two regression tests cover
failed writes and cleanup failures. Logs were saved locally under build/diagnostics.

## Review before powered testing

Check the two-core physical RAM ownership against the local address views,
CPU1's startup gate, CPU2's M0 boot and the TI GEL reset hooks. Check target
read/write behavior while running, field consistency, cleanup after partial
startup, communication failures and CLI exit. The vendor server halts a core
when its client closes. Offline tests cover selected protocol and memory checks.
Hardware timing and recovery behavior still need verification.

The retained source profile is `LEADSHINE_FINGER_MTR_1`, with a 0.3 A M1
default limit and `HAND_ID=4` encoder constants intended for unloaded motors.
These constants require confirmation for the connected motor. Initialization
briefly enables PWM on all six channels for current-offset calibration.

## Included artifacts and reproduction

The branch explicitly includes selected files under the normally ignored
`build/` directory so reviewers can inspect the exact source input and outputs.

- `build/ti-bringup/firmware-sources.zip` contains both isolated firmware projects,
  shared headers and generated SysConfig sources. Its SHA-256 is pinned by
  `build_ram.py`. Extract it into a separate directory to inspect the C sources.
- `build/ti-bringup/manifest.json`, CPU1/CPU2 executables, maps, linker XML,
  build logs and the cJTAG target configuration record the flash-linked builds.
- `build/ti-ram/manifest.json`, CPU1/CPU2 executables, maps and logs record the
  RAM builds. Runtime workspaces, object files and debug-session logs stay local.

The archived generated CCS makefiles contain paths from the build machine.
The Python RAM builder reconstructs include paths from the archive and accepts
`--compiler` to select the TI C2000 compiler installation. The build used
TI C2000 25.11.1.LTS. The server defaults to CCS 12.8.1. Existing Python with
the standard library is sufficient for the targeted checks.

```powershell
python -m unittest discover -s tests -p 'test_ti_*.py'
python scripts/superomegatests/ram_test/check_images.py
node --check scripts/superomegatests/ti_server.js
# Optional offline rebuild with the TI compiler installed
python scripts/superomegatests/ram_test/build_ram.py
```

See the runbook for bench commands and the dated hardware results.
