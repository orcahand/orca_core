# TIDA-010992 motor test runbook

See [REVIEW.md](REVIEW.md) for the branch history, saved artifacts, verification
results and remaining hardware checks.

The importable `ti_motor` API is also used by the existing motor prompt.
See the [Windows kit guide](../../ti_motor_control/README.md) for Python
examples and commands with parameters, including `get_position degrees`,
`get_velocity`, `set_velocity 15`, `start`, and `stop`.

For a scripted API check, open `ti_motor_control/motor_control.bat` and choose
**2 — Boot RAM and verify both cores**. Wait for RAM staging to pass and leave
the launcher open at its menu. The smoke script uses the staged session in
place of menu action 3. With the bench ready for powered initialization,
run the following from the repository root.

```powershell
python scripts/superomegatests/ram_test/api_smoke.py
```

The default command checks telemetry and setting readback with M1 stopped.
The optional `--pulse` adds a brief run after a 10-second countdown.
`WinError 10061` means the local DSS connection was refused. Check that Boot RAM
succeeded and that the script's `--port` matches the launcher's `Port` setting
(4444 by default).

**The RAM build passed its first powered bench test on December 1.** Both cores
initialized, M1 telemetry was live, and a speed-reference write read back
correctly. A brief run produced encoder movement that the operator also observed.
The stop request and inactive state read back as zero. A subsequent JTAG error
prevented final settings restoration. Recover the debug connection with motor
power off before the next run. The test used temporary RAM programs.

## Temporary RAM build

1. Use an idle board with the drive power stage disabled and logic power
   available. Start the server as in step 1 below. The CCS window can stay closed.
2. From the repository root, run the staging command.

   ```powershell
   python scripts/superomegatests/ram_test/bench_ram.py stage
   ```

   The command checks both executable hashes and their ELF memory ranges before
   connecting. It writes CPU1's initialized RAM segments and compares them
   against the executable on target. CPU1 then assigns D4/D5 and GS3/GS4 to
   CPU2 and waits before drive initialization. The command uploads and verifies
   CPU2 at its M0 RAM entry and leaves both cores halted. Record the exact
   result. A failed check ends this run.
3. For powered initialization, confirm the board and motor match the TIDA-010992
   E1 setup, the Leadshine M1 profile and the loaded encoder calibration.
   The source selects `HAND_ID=4`, labeled for unloaded motors, with a 0.3 A
   default M1 limit. Verify the motor supply, clearance and bench stop. The
   stock startup enables PWM briefly for current-offset calibration on all six
   channels, even with all motion requests clear. Once the setup is ready,
   keep the same server session and logic power and run the following command.

   ```powershell
   python scripts/superomegatests/ram_test/bench_ram.py controls
   ```

   This command verifies both images again, releases CPU1's wait, and starts
   CPU2 from its RAM image. It checks initialization and advancing interrupt
   counters on both cores, plus M1's idle state, faults and current limit.
   At the motor prompt, compare the displayed bus voltage with the bench
   supply and follow the live reads and brief M1 test in steps 3 and 4 below.
   If calibration stalls, a fault appears or communication drops during powered
   testing, use the bench stop and record the failure before retrying.
4. Confirm M1 has stopped, exit the CLI, disable drive power and stop the server
   as in step 5. Loss of logic power discards the RAM session. A fresh run starts
   at staging. Normal flash boot is available again on the next normal power-up.

The artifacts are in `build/ti-ram/cpu1` and `build/ti-ram/cpu2`. To reproduce
them from the prepared source archive, or check them offline, run:

```powershell
python scripts/superomegatests/ram_test/build_ram.py
python scripts/superomegatests/ram_test/check_images.py
```

The C28x linker reports the explicitly selected assembly entry `code_start`
for each core. The validator checks both load and run addresses in 16-bit
words. The two cores can have the same numeric address for different physical
RAM. CPU2's D4/D5 window is allocated before the debugger accesses it.

## How long to reserve

| From plugging in | Expected result |
| --- | --- |
| About 1–3 minutes | Detect the probe, start DSS, and read CPU1 connection state and program counter. |
| About 5–10 minutes total | With a matching executable in hand, both cores initialized, and the bench ready, verify telemetry, read back a setting, briefly run M1, and confirm it stops. |

These estimates cover the installed-firmware path. The first successful RAM
bench run took about six minutes including debug-server startup retries.

## Installed-firmware sequence

### 1. Connect the idle board and start the server

Release the probe from any CCS debug session. With the motors stationary, connect
the XDS110 to the board and PC, and power the board using the normal bench setup.
The CCS window can stay closed. Open PowerShell and check for the probe.

```powershell
Set-Location 'C:\Users\punit\OneDrive\Documents\GitHub\orca_TI'
& 'C:\ti\ccs1281\ccs\ccs_base\common\uscif\xds110\xdsdfu.exe' -e
```

Once the XDS110 appears, start the launcher. It configures two-pin cJTAG (OSCAN1)
and waits up to 120 seconds for the server. Use
`-StartupTimeoutSeconds` to adjust that limit. Debug-server operations allow
60 seconds, and the RAM bench client allows 70 seconds for a reply.

```powershell
.\scripts\superomegatests\start_ti_server.ps1
```

Expect CPU1 on 127.0.0.1 port 4444 and CPU2 on port 4445. If startup fails, check
`build/ti-session/server.stderr.log` and `server.stdout.log`, then use step 5 to
release the launcher before retrying.

### 2. Inspect CPU1 and verify the installed image

**If the matching executable is unavailable**, run the command below. Record
`connected`, `halted`, and `pc`, then go to step 5. This is the next test we can
do with the current files.

```powershell
python scripts/superomegatests/check_ti.py
```

**If a candidate executable is available**, use this command for the same
connection check plus firmware verification. Replace the example path with the
CPU1 executable from the build believed to be on the board.

```powershell
$program = 'C:\path\to\installed-build\cpu1.out'
python scripts/superomegatests/check_ti.py --program $program
```

The check verifies program memory, resolves field addresses and sizes from the
debug symbols, and prints two telemetry samples. If verification or symbol
resolution fails, record the error and go to step 5. TI's TestServer halts the
connected CPU when this client closes. A stationary interrupt count on a halted
CPU is expected.

### 3. Confirm the control loop is running with M1 stopped

Proceed when the image verified, the normal CPU1/CPU2 startup has completed, the
initialization flag is 1, and the M1 run request is 0. If startup is incomplete,
record the state and go to step 5. After the inspection client halts an initialized
CPU1, the following command re-verifies the image and resumes CPU1. CPU2 must
already be in its expected running state.

```powershell
python scripts/superomegatests/omegasuperultimateamazingsuperbextraviganttests.py --program $program --resume
```

At the `ti-motor>` prompt, issue each command separately.

```text
read flagInitializeDone
read flagEnableRunAndIdentify
read ISRCount
read VdcBus_V
read faultMtrNow
read faultMtrUse
read ISRCount
read maxCurrent_A
```

Continue only if initialization is 1, the run request is 0, the second interrupt
count has advanced, the bus voltage agrees with the bench supply, and both
fault values are zero. Confirm the current limit against the installed motor
profile. The offline Leadshine build defaults to 0.3 A. The colleague's proposed
0.5 A still needs confirmation for the installed setup. If a check fails, record
the readings, type `exit`, and go to step 5.

### 4. Read back a setting, briefly run M1, and confirm the stop

With the run request still 0 and the current limit confirmed, record the
original speed reference, then set and read back the proposed 15 Hz reference.

```text
read speedRef_Hz
speedRef_Hz 15.0
read speedRef_Hz
```

Once the readback is 15.0 and the motor has clearance, enter
`flagEnableRunAndIdentify 1`. Observe M1 briefly and issue
`flagEnableRunAndIdentify 0` to stop it. Use the bench stop if motion is
unexpected or the CLI loses communication. Check the stop and fault readings
before exiting the CLI.

```text
read flagEnableRunAndIdentify
read speed_Hz
read faultMtrNow
exit
```

Record whether motion was observed, the run request returned to 0, speed settled
near zero, and any fault appeared. On normal exit the CLI requests a stop and
restores the other writable settings from its startup snapshot.

### 5. Release the probe and record the result

```powershell
.\scripts\superomegatests\start_ti_server.ps1 -Stop
```

Append a dated entry after each bench session. Include elapsed time, the last
step reached, measured values or the exact error, and the next action.

| Date | Result | Next action |
| --- | --- | --- |
| 2026-11-30 | XDS110 communication and a reversible RAM write were confirmed. Two older executables failed firmware verification. CPU1 and CPU2 were built offline. Motor motion is untested. | Reconnect and inspect CPU1. Obtain the installed CPU1 executable with symbols before trying motor settings. |
| 2026-11-30, 9:09–9:10 p.m. CT | About 90 seconds from probe detection to shutdown. Step 2 read CPU1 twice: connected, halted, PC `0x3FEAA2`. DSS reported `Values at address 0x080001@Program do not match` for both the rebuilt CPU1 image and the older download. Both extracted downloads and both archive copies contain the same older CPU1 binary. No resume, motor write, spin, or flash was attempted. The server was stopped and both listeners closed. | Verify a different CPU1 executable from the actual programming session before proceeding to telemetry. |
| 2026-11-30, offline | Built and checked both RAM images. Reconstructed CPU1's 21,025 words and CPU2's 21,468 words from the upload chunks and compared them byte for byte with the executables. Both flash builds were rejected. The compiler confirmed all 43 CLI field names and widths. All 13 offline tests passed. USB scan found 0 probes. | Stage and verify both RAM images with the drive disabled when the probe returns. Powered initialization and M1 motion are pending. |
| 2026-12-01, readiness check | All 13 targeted tests passed again. Both RAM image hashes and memory ranges passed validation. Server JavaScript parsed, CCS and the target configuration were present, and the runtime configuration was prepared. USB scan found 0 probes. | Connect logic power and the XDS110 with the drive disabled for the first RAM staging test. Hardware validation of this path remains pending. |
| 2026-12-01, 7:23–7:30 p.m. CT | Detected XDS110. Extended startup timeouts after DSS stalled. Both RAM images uploaded and verified, with CPU1 halted at `0xC041`, stage 1, and CPU2 at `0x0`. All 43 M1 fields resolved. Powered calibration completed on both cores. M1 bus was 23.97 V, limit 0.3 A, faults zero, and ISR count advanced. Set speed reference from 5 to 15 Hz and verified readback. Brief run changed encoder 2,927 to 17,798, reported approximately -4.40 Hz, and was visually confirmed by the operator. Stop request and active flag both returned to 0, with speed about -0.059 Hz and fault 0. A later JTAG error -1135 caused memory reads and final settings restoration to fail. Server stopped. | Switch off motor supply, recover JTAG, and inspect state. Steady 15 Hz tracking and direction remain unverified. |
| 2026-12-01, 7:32 p.m. CT | Operator switched off the bench supply and left laptop USB connected. Restarted DSS for a read-only recovery attempt. Target connection failed with IcePick error -2131, unable to access device register. Stopped the server again. All 13 offline tests passed after the timeout changes. | Recovery remains pending with board logic powered. Start the next session by staging both RAM images again and confirming motor setup before powered calibration. |
| 2026-12-01, subsequent operator run | Operator reported motion for about half a second followed by a stop without a stop command. First enable write succeeded. A repeated enable write and correctly spelled active-flag read failed with memory-access error 0x200000. Server log recorded CPU2 JTAG error -1135, and cleanup's stop write failed. Operator confirmed motor supply off. Saved debug logs under build/diagnostics. Updated CLI to abort on target-write failure and preserve the original error through failed cleanup. All 15 tests pass. | Investigate powered JTAG stability and the physical stop before another motor run. |
| 2026-12-01, Python API test | A 0.30-second run at a 15 Hz reference and 0.3 A passed the API's start/stop and readback checks. Both run and active flags were 0 afterward, speed was about -0.005 Hz and faults were 0. The speed reference was restored to 5 Hz and verified while halted. Raw encoder count changed from 28,941 to 13,946. The reported multi-turn angle jumped from -318° to 43,725°. | Treat the multi-turn position as unverified. The encoder source overwrites the angle register before checking CRC, which can pass an unshifted value to wrap tracking when validation fails. |
| 2026-12-01, Python API repeat | Restaging without a power cycle stalled before motion. CPU2 reported initialized while CPU1 stayed at 0. After a board power cycle, target access returned -2131 until the probe was reconnected. The cold repeat passed and the operator saw M1 move briefly and stop. The encoder changed from 14,109 to 18,581. The multi-turn angle jumped from -155° to 32,351°. Run and active flags were 0, faults were 0, and measured speed settled near zero. Verified 5 Hz restored and stopped DSS. | Use a cold start for repeat tests on this build. Investigate the CPU1 startup stall and record encoder CRC errors before trusting the turn count. |
| 2026-12-01, Easy Controls speed report | The operator reported little visible distinction between 2 Hz and 15 Hz. Retained logs verify successful writes and readbacks at 1, 2, 5 and 10 Hz. The 2 Hz start and stop writes were about five seconds apart. Available measured-speed data was captured after a stop. | Capture target, ramped and measured speeds while M1 is active. The Easy Controls status option now prints these values together with the current limit and demand. |
| 2026-12-01, low-speed stutter | The operator reported smooth motion at 1 Hz and slow motion followed by stuttering and a speed surge at 2 Hz. The latest 2 Hz write was acknowledged and read back about 1.35 seconds before start. The log shows no intervening speed writes during the 9.28-second run. Stop was acknowledged and the active flag read 0. The profile lists a nominal 5 Hz minimum frequency. Firmware changes from startup closed-loop state to normal run after about two seconds and clears the d-axis current reference at that transition. Whether the reported surge coincided with this transition is unknown. | Diagnose low-speed tracking before further motion. Compare controller state, target, ramped and measured speed, and current demand around the surge. Save encoder feedback and CRC data if available. |

The December 1 recovery session used a temporary runtime directory. Its stop
command is:

```powershell
.\scripts\superomegatests\start_ti_server.ps1 -Stop -RuntimeDirectory (Join-Path $env:TEMP 'orca-ti-bench-20261201')
```

## Prepared local build

`build/ti-bringup` contains the CPU1/CPU2 executables, matching linker maps,
build logs, source archive, and `manifest.json`. They are offline build artifacts
and have not been flashed or loaded. The source copy enables level 4 speed
control, disables the automatic demo, retains the Leadshine profile and
calibration constants, and includes debug symbols. The build also repairs missing
generated-source rules/shared headers and updates the SysConfig CLB clock option.

These artifacts describe the newly built program. They do not establish the
addresses or calibration of the firmware already on the board. The existing
board failed verification against both pre-existing local executables; its old
fixed address table produced invalid Boolean values after startup.

The launcher defaults to CCS 12.8.1 and `build/ti-bringup/target-cjtag.ccxml`.
Use `-PrepareOnly` to generate the runtime configuration with the board
disconnected. Use `-Ccxml`, `-CcsRoot`, `-RuntimeDirectory`, or `-Port` to
override local paths or the base port.

Run the offline protocol checks with:

```powershell
python -m unittest discover -s tests -p 'test_ti_*.py'
```
