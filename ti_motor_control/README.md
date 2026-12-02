# TIDA-010992 Windows motor control kit

Copy this entire folder to a Windows PC, extract it if it arrived as a ZIP,
and open `motor_control.bat`. The menu starts the TI debug server, uploads
the bundled RAM programs, verifies them, and opens the M1 control prompt.
Firmware executes from RAM for this procedure. Logic-power loss discards the
session, so repeat Boot RAM after a power cycle.

The December 1, 2026 bench test confirmed both-core startup, live M1 readings,
setting writes, visible motor movement and a stop command. The test later lost
JTAG communication. Read the recovery section before operating the board.

## Equipment and software

- A TIDA-010992 E1 board with F28P650DK9 and an XDS110 connected in two-pin
  cJTAG mode. The launcher prepares OSCAN1 configuration.
- The Leadshine motor setup used by the source profile
  `LEADSHINE_FINGER_MTR_1`. M1's default current limit is 0.3 A. The retained
  `HAND_ID=4` encoder constants are intended for unloaded motors. Confirm these
  parameters against the actual motor before using this kit on another setup.
- The board's normal bench supply and a readily accessible supply stop.
  The tested bus voltage was approximately 24 V. Use the supply settings
  specified for the actual board and motor.
- Windows PowerShell 5.1 or later and Python 3.10 or later. Runtime scripts use
  Python's standard library.
- Code Composer Studio 12.8.1 with the C2000 device support and XDS110 drivers.
  The tested installation is `C:\ti\ccs1281\ccs`. CCS's debug session must
  release the probe. The CCS application window can stay closed.

The PC needs a CCS installation even when the application window is closed.
The launcher uses its DSS tooling and TI's installed TestServer library.
Compiled programs, symbols, maps and target configuration are included here.

## Configure this PC once

1. Place the complete `ti_motor_control` folder in a writable local directory.
   Extract the ZIP before launching. Keeping all files together also supports
   paths containing spaces.
2. Open `settings.json` in a text editor. Set `CcsRoot` to the CCS directory
   containing `ccs_base`. JSON paths use doubled backslashes.
3. Leave `PythonExe` empty to try `py -3`, then `python` when `py` is absent.
   To select a particular installation, set the full Python executable path.

   ```json
   {
     "CcsRoot": "C:\\ti\\ccs1281\\ccs",
     "PythonExe": "C:\\path\\to\\Python\\python.exe",
     "Port": 4444
   }
   ```

4. Open `motor_control.bat` and choose **1 — Check files and software**.
   It checks Python, CCS, both executable hashes and memory ranges, and prepares
   the runtime target configuration. Expected messages include
   `cpu1 RAM ranges and SHA-256 verified` and the equivalent for CPU2.
5. Read the runtime log path printed by the launcher. Each extracted folder
   gets a stable temporary directory based on its path. The workspace and
   live logs are stored there, outside this shareable folder.

The default ports are CPU1 on `127.0.0.1:4444` and CPU2 on `127.0.0.1:4445`.
Changing `Port` changes the base port, with CPU2 using the following port.
Use a single launcher window for a board.

## Boot both RAM programs

1. Keep motor motion disabled and all motor mechanisms clear. Connect the
   XDS110 to the board and PC. Release any CCS debug connection.
2. Apply board logic power using the normal board procedure. Laptop USB can
   power the probe while the target still needs its own supply. The supply-off
   recovery attempt on the tested setup could detect USB but could not access
   the target. If separate logic and drive supplies are available, keep drive
   power off through staging. A shared supply must power logic for JTAG access.
3. Choose **2 — Boot RAM and verify both cores**.
4. Allow up to two minutes for server startup. Debug operations have a 60-second
   timeout and the RAM client allows 70 seconds for a reply.
5. Wait for the successful staging message.

   ```text
   Both RAM images verified on target. Both cores halted before drive initialization.
   ```

The command writes checked RAM segments, verifies CPU1, and runs CPU1 to a
startup gate. CPU1 assigns RAM ownership to CPU2, allowing CPU2's image to be
uploaded and verified. Both cores finish halted before drive initialization.
The server remains available for the Operate action.

If staging fails, record the error and follow recovery. Proceed to Operate
after staging succeeds in the same logic-power session.

## Easy Controls for M1

After **2 — Boot RAM** succeeds, choose **6 — Easy Controls for M1** when the
powered setup is ready. Initialization briefly enables PWM on all six channels
for current-offset calibration. The menu opens once both cores initialize.

| Key | Action |
| --- | --- |
| `1` | Start M1 at the displayed speed target. |
| `2` | Request a stop and verify that the controller reports inactive. |
| `3` | Enter a speed in electrical Hz and see the target read back. Press Enter to keep the current target. |
| `4` | Show run state, target, ramped and measured speeds, current demand and limit, bus voltage and faults. |
| `Q` | Stop M1, restore the session's original settings and return to the BAT menu. |

Each choice takes effect when you press Enter. Use the bench supply stop if
communication drops during motion.

### Check speed tracking

Use **4** during a controlled run to compare target, ramped, measured and
filtered speed. An idle reading after **2** shows the stopped state. The ramped
value is the reference used by the speed controller. This Leadshine profile
sets the nominal minimum frequency to 5 Hz. A 2 Hz setting can read back
correctly even though tracking at that speed is unverified.

If the ramped value approaches the target but measured speed differs, check
current demand against its limit and record the faults. If measured speed jumps
or reverses unexpectedly, stop the run and save the readings for diagnosis.

## Initialize the drives and open the M1 prompt

1. Confirm the motor profile, encoder setup, supply and clearance. Apply drive
   power if it was held off during staging. Keep board logic power uninterrupted.
2. Choose **3 — Operate M1**. This releases the staging gate, configures the
   board, boots CPU2 and performs current-offset calibration. Startup briefly
   enables PWM on **all six channels**, even with M1's run request clear.
3. Wait for both cores to finish initialization. The command checks advancing
   interrupt counters on both cores, M1's run request, faults and current limit.
   Calibration can take tens of seconds. The initialization wait is 90 seconds.
4. The `ti-motor>` prompt appears after the checks pass. A successful idle line
   should show a bus voltage consistent with the supply, a current limit near
   0.3 A, a run request of 0 and faults of 0.

Use the prompt in this window to read and write M1. Keep this window open during
control. The motor session holds both debug connections.

## Motor functions at the prompt

Enter a function followed by its arguments, one command per line.

| Command | Action |
| --- | --- |
| `get_position` | Read motor shaft position in turns relative to the firmware's encoder reference. |
| `get_position degrees`, `get_position radians`, `get_position counts` | Select an output unit. Counts are the raw single-turn encoder reading and wrap each revolution. |
| `get_velocity` | Read the measured signed speed in electrical Hz. |
| `get_velocity_target` | Read the requested speed in electrical Hz. |
| `set_velocity 15.0` | Set the signed speed reference in electrical Hz. |
| `get_current`, `get_current_limit` | Read measured stator current or the configured current limit in amps. |
| `set_current_limit 0.3` | Set the current limit in amps. Use the matching motor profile. |
| `get_status` | Read initialization, run request, active state, faults, voltage and interrupt count. |
| `get VdcBus_V`, `set speedRef_Hz 15.0` | Read a named firmware field or write a supported setting. |
| `start`, `stop` | Set or clear the run request. Start checks initialization and faults. Stop checks that the controller reports inactive. |
| `reset speedRef_Hz`, `reset` | Restore a setting or stop and restore the settings captured when the prompt opened. |

The position reading describes the motor shaft relative to the firmware's
encoder reference. The reference can change as M1 enters closed-loop control.
The Python API bench test found spurious multi-turn jumps during both brief
runs. Use the angle as diagnostic telemetry until the encoder wrap tracking
is verified.
Commanding or holding a position requires a position controller in the firmware.
`read FIELD` and `FIELD VALUE` remain available. Type `help` for the full
list of firmware fields.

## Read values before motion

Enter each line at `ti-motor>` and inspect its reply.

```text
read flagInitializeDone
read flagEnableRunAndIdentify
read flagRunIdentAndOnLine
read VdcBus_V
read faultMtrNow
read faultMtrUse
read maxCurrent_A
read ISRCount
read ISRCount
read speed_Hz
read encNow
```

Before a run, expect initialization 1, run request 0, controller active 0,
fault values 0 and a 0.3 A current limit. The interrupt count should advance.
Compare bus voltage with the physical supply. Investigate any inconsistent
reading before enabling the motor.

## Set a speed and briefly run M1

1. Save the original speed reference, then set and read back 15 Hz.

   ```text
   read speedRef_Hz
   speedRef_Hz 15.0
   read speedRef_Hz
   ```

2. Once the mechanism has clearance, issue the run command.

   ```text
   flagEnableRunAndIdentify 1
   ```

3. Observe M1 briefly. Read feedback and faults as needed, then issue the stop
   command promptly. Use the physical supply stop if motion is unexpected or
   the CLI loses communication.

   ```text
   read flagRunIdentAndOnLine
   read speed_Hz
   read encNow
   read Is_A
   read faultMtrNow
   flagEnableRunAndIdentify 0
   ```

4. Check the stop request, controller state, speed and faults. Allow speed to
   settle and confirm physically that motion has stopped.

   ```text
   read flagEnableRunAndIdentify
   read flagRunIdentAndOnLine
   read speed_Hz
   read faultMtrNow
   ```

The successful brief test reported approximately -4.40 Hz during startup with
a positive 15 Hz reference. Steady 15 Hz tracking and direction have yet to be
verified. Check direction against the mechanism before extending the run.

## Finish a session

1. Set `flagEnableRunAndIdentify 0` and confirm the stop as above.
2. Enter `exit` at `ti-motor>`. On a healthy connection the CLI requests a stop
   and restores the other writable settings captured when it opened.
3. The launcher stops its server after the control process ends and releases
   the probe. TI's TestServer halts a core when its client disconnects.
4. Switch off the motor supply. Keep motor wiring connected while removing
   power at the supply. USB can remain connected.
5. Choose **Q** to release any staged server and close the launcher. A new control session starts with
   **Boot RAM** again, including after a normal CLI exit.

Menu **4 — Stop the server** is also available after staging or a failed
startup. Finish motor control through the stop command and `exit` first.

## Recover from communication or startup errors

If communication fails during powered operation, switch off the motor supply
at its source. A failed connection can prevent both the stop write and settings
restoration. Use the physical stop when feedback is unavailable.

1. Save the error and the runtime logs before another Boot action replaces them.
   The menu prints the runtime directory after setup or an error.
2. Choose **4 — Stop the server** and release any CCS debug session.
3. Check probe wiring, ground, two-pin cJTAG selection and board power. Keep
   the motor clear. Power-cycle the board using its normal procedure.
4. Restore the logic power needed for JTAG, and repeat **Boot RAM**. Check both
   verification messages before choosing Operate again.
5. If target access still fails, collect the logs for review and leave motor
   supply power off.

| Message or symptom | Action |
| --- | --- |
| Python missing or too old | Set `PythonExe` in `settings.json` to Python 3.10+. |
| DSS launcher missing | Set `CcsRoot` to the CCS directory containing `ccs_base`. |
| Port already in use | Close the active control session, stop its server and keep one launcher window. Check other tools using 4444/4445. |
| Server startup timeout | Inspect `server.stdout.log`, `server.stderr.log` and `workspace/.metadata/.log` in the printed runtime directory. Stop the server before retrying. |
| RAM validation or image hash failure | Re-extract a clean copy of this kit or rebuild and validate the matching pair. |
| Expected an idle, halted core | Stop the current control session and start a fresh idle staging session. |
| Expected the staged CPU1 wait loop and CPU2 RAM entry | Stage both images again in the same logic-power session. |
| Initialization timeout or a fault value | Stop the session, switch off motor power and inspect the board, calibration and logs. |
| CPU1 stays uninitialized after warm restaging | A repeat test stalled in this state. Power-cycle the board and reconnect the probe before staging again. |
| JTAG `-1135` | The tested link failed with this error after a successful run and stop. Perform the recovery procedure. The cause remains unresolved. |
| IcePick `-2131` | Target registers could not be accessed. The tested supply-off attempt returned this error. Confirm target logic power and wiring before retrying. |

## Command-line use

Open Command Prompt in this folder. Each command returns an exit code.
The menu is available by running `motor_control.bat` without arguments.

```bat
motor_control.bat -Action check
motor_control.bat -Action boot
motor_control.bat -Action easy
motor_control.bat -Action operate
motor_control.bat -Action stop
```

Boot and Operate follow the same hardware conditions described above.
Easy opens the numbered controls. Operate opens the interactive `ti-motor>`
prompt. In menu mode, the launcher returns to its menu after the control
session ends.

To invoke a function directly, first complete **Boot RAM**. From this folder,
run Python with the staged image directory and a function with its parameters.
This claims the staged session, completes powered initialization, and releases
both connections on exit. Follow the Operate power and calibration steps above.

```bat
python -m ti_motor --ram-dir build/ti-ram get_position degrees
```

To open Easy Controls directly from Python's command line, use
`python -m ti_motor --ram-dir build/ti-ram --easy` after Boot RAM.

Use `--interactive` to keep the motor prompt open after a call. For example:

```bat
python -m ti_motor --ram-dir build/ti-ram --interactive set_velocity 15.0
```

Setting a velocity reference leaves the run request unchanged. Use `start` and
`stop` at the prompt when ready. If using a non-default port in `settings.json`,
pass the same base port with `--port`. Boot RAM again before opening a new
staged session.

## Import the Python library

Run Python from this folder, or include this folder on the importing project's
Python path. After **Boot RAM** succeeds, this example opens both cores,
completes powered initialization and reads telemetry. Use the same powered
calibration conditions as **Operate M1**.

```python
from ti_motor import open_ram_motor

with open_ram_motor(directory="build/ti-ram", port=4444) as motor:
    print(motor.get_status())
    print(motor.get_position("degrees"))
    print(motor.get_velocity())
    motor.set_current_limit(0.3)
    motor.set_velocity(15.0)
    print(motor.get_velocity_target())
```

Use `motor.start()` and `motor.stop()` inside the same session for motion.
The context attempts a stop if it issued a run request and then releases both
connections. Pass `restore_settings=True` to also capture and restore writable
settings, as the console does. TI's server halts the cores on disconnect. If
JTAG fails during motion, use the physical supply stop.

For an already initialized CPU1 session with a matching symbol file, use
`MotorController.connect(program, port=4444, resume=True)`. This path verifies
the image and resolves addresses. It assumes CPU2 is already initialized if the
firmware depends on it. Omit `resume` to leave the core's run state as found
while the connection is open.

## Files, sharing and review

Share this entire folder or its ZIP. The runtime folder in the Windows temporary
directory belongs to the current PC. A colleague needs their own CCS and Python
installations and should update `settings.json` for that PC.

| Location | Contents |
| --- | --- |
| `motor_control.bat` and `launch.ps1` | Windows entry point, menu and action handling. |
| `settings.json` | Local CCS path, optional Python executable and base port. |
| `ti_motor` | Importable motor API, terminal entry point and RAM boot logic. |
| `scripts/superomegatests` | The tested DSS client, server and motor CLI. |
| `scripts/superomegatests/ram_test` | RAM uploader, validator, builder and linker layout. |
| `build/ti-ram` | Exact RAM executables, symbols, maps, hashes and build logs. |
| `build/ti-bringup/target-cjtag.ccxml` | F28P650DK9 XDS110 target configuration. |
| `build/ti-bringup/firmware-sources.zip` | Prepared source projects and generated configuration for review or rebuild. |
| `tests` | Offline tests for the motor API, CLI, DSS protocol and RAM staging. |

The package retains the source's notices and the project `LICENSE`.
Optional review commands, run from this folder, are:

```bat
python -m unittest discover -s tests -p "test_ti_*.py"
python scripts/superomegatests/ram_test/check_images.py
```

An optional rebuild needs the TI C2000 25.11.1.LTS compiler. The builder accepts
an alternate compiler directory through `--compiler` and reconstructs include
paths after extraction. Rebuilding replaces the generated RAM outputs in this
folder, so preserve a copy of the delivered kit for comparison.

```bat
python scripts/superomegatests/ram_test/build_ram.py --compiler "C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS"
```

## Bench record

December 1, 2026 used both bundled RAM images with successful on-target
verification. All 43 CLI fields resolved from debug symbols. Both cores
completed calibration, initialization and interrupt checks. M1 reported 23.97 V,
a 0.3 A limit and zero faults. The reference changed from 5 to 15 Hz and read
back correctly. Encoder count changed from 2,927 to 17,798 during the brief run,
and the operator confirmed visible motion. After the stop command, run request
and active flag were 0, speed was about -0.059 Hz and the fault value was 0.

A later JTAG `-1135` error prevented final readings and settings restoration.
After supply power was switched off, a read-only recovery attempt failed with
`-2131`. Powered recovery and sustained speed/direction testing remain pending.
The standalone Windows wrapper is checked offline for relocation and setup.
The powered test above used the included underlying scripts.

A subsequent operator run on December 1 moved M1 for about half a second before
it stopped without an operator stop command. The first enable write succeeded.
The next write and the correctly spelled `read flagRunIdentAndOnLine` failed
with memory-access error `0x200000`. TI's server log recorded CPU2 JTAG error
`-1135` first. Cleanup's stop write also failed. The log establishes a lost
debug connection. The reason for the physical stop remains undetermined.
The operator then switched off motor supply power.

The updated CLI exits on the first failed target write, attempts its stop and
restore cleanup, and preserves the original error if cleanup also fails. It
prints an explicit supply-off instruction on cleanup failure. All 15 offline
tests pass, including the communication-error regressions. Debug-link stability
under powered motor operation still requires investigation.
