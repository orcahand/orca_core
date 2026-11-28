# Handover: testing the rig's hand measurement (2026-11-26)

For Clemens, or the coding agent he works with. Paste this file as the prompt, or read it as a checklist.

## What this is

Your `visual-calibration` branches, carried on as `internal/rig-calibration` in orca_core and orca_ui
(internal, not for main). The goal is that in-house assemblers measure each right hand's joint ranges
on your two-camera turntable rig from orca-ui, and get per-hand accuracy numbers.

**Status: built and tested in software (orca_core 2425 tests, experiments 174, orca_ui 612; the setup
below was rehearsed from fresh clones). Tested on a real hand's board on 26 Nov: firmware bench A1–A7 and
board-store B1–B5 passed; the port-held bug B4 found is fixed. Not yet run end to end on the rig.** Expect
bugs on hardware. That is what this test is for.

**Not in these branches:** what Clemens and Leander pushed to `visual-calibration` after 23 Nov
(orca_core `joint_map.yaml`, the rig results snapshot; orca_ui's "0 · Setup" step). Don't merge
`visual-calibration` into these branches; Diego decides how they come together.

**Ground rules for this test:**
- Commit fixes on these branches in small commits; never merge into main.
- Flash firmware only onto a spare board. Ask Diego before flashing a hand's board.
- There is no pass mark for accuracy yet: report the numbers.
- Stop and report before anything that could damage a board, a hand or the rig.

**Writing to the hand's board is optional for this test.** It needs the firmware branch
`internal/board-calibration-store` (its `HANDOVER.md`), with the board flashed to FW 4. Without an
orca_firmware checkout found (beside orca_core, or `ORCA_FIRMWARE_REPO`), or on a board before FW 4, the
one button skips the write and ends BOARD NOT WRITTEN, saying how to fix it; Write to board says it is
not offered and why. Everything else works.

**Each hand's files** (`~/.orca/hands/<hand id>/`), one per unit, each with when it was measured and
when it was chosen: `calibration.yaml` (the motor calibration), `touch_zero.yaml` (the touch zero) and
`joint_ranges.yaml` (the measured ranges). At connect the version chosen later is in force, this
computer's or the board's.

## What changed from your branch

- Adapted to orca_core 0.14 / orca_ui 0.6. The ranges in force come from orca_core, with no copy of the
  hand's config: per unit (motor calibration, touch zero, joint ranges) the version chosen later, this
  computer's file or the hand's board (nothing copied from the board), else the package's
  (`orca_core.hand_units`; the rig's archive of a hand uses `hand_units.stored_in_force`).
- **The rig's own files moved out of the repo** into `~/.orca/rigs/<rig id>/`: `calibration.yaml`,
  `turntable_calibration.yaml`, photo sessions and hand runs (`runs/<hand id>/<YYYYMMDD-HHMMSS>/`). The rig
  id is the rig board's rig ID, else its USB serial; `python -m visual_calibration.rig_home adopt-id` gives
  a rig filed under its USB serial its rig ID in place (recorded in its rig.yaml). A file still in
  `rigs/v1/camera-rig/` is read, with a warning, until the rig has its own. See `visual_calibration/rig_home.py`.
- **Two cameras required; the Python backend owns both** (`visual_calibration/rig_cameras.py`, served
  under `/api/visual-calibration/cameras`). The browser only previews. A preflight proves which camera
  is which: each one's exposure is cut through uvcc and exactly one stream must darken. With the tower on
  the plate, each camera's height must match its mount (A ~250 mm, B ~470 mm).
- The full rig calibration tunes each camera's focus on the tower, never its exposure (28 Nov): that is
  config.yaml's, 300 (30 ms) for the hand photos. An exposure in a rig's rig.yaml (an earlier tuning
  wrote one) is ignored at load and dropped at its next save (`camera_tune.py`; `rig_config.RIG_FIXED_UVC`).
- The 12-tile tube (tower v2) is the configured calibration object.
- The rig board is found only by its USB serial or its rig identity, never "a free board with one motor".
- `python -m hand_study.run_hand`: one run per hand, the short protocol (`hand_study/protocols.py`;
  `--protocol full` for the 4-point block). It plans in joint angles over the model's ranges and commands
  each joint at the same share of its range under the ranges in force (the same motor targets in every
  run), collects the 58-pose training block (each joint at its low end, two thirds and high end, 6
  random) plus the fixed 26-pose held-out set (`hand_study/heldout_v1.json`, the same in every run) at 5
  plate stops, with the solve workers beside it. A pose's bad photo (mask_only over its camera's
  limit: A 0.15, B 0.20) is left out and the pose solved again; the pose stays while each camera
  keeps 2 good views. A view whose mask misses the fingers shows a wrong solve: never left out, the
  pose is suspect. It stages the fitted hard stops in the run (`proposed/joint_ranges.yaml`),
  scores the board's ranges and the fit on the held-out poses (`proposed/accuracy.json`: RMS, median,
  max, n poses and values, a 95 % bootstrap range), keeps the board's range for a joint whose fit is
  worse in 95 % of the resamples and by at least 0.2° held-out RMS (and for every joint when the
  result is still worse overall by as much), fails
  the run with fewer than 20 held-out poses scored or a held-out RMS above 3.5° (warns above 3.0°;
  a joint above its own level, the most of the six reference runs + 1.0° with each run's worst pose
  and an outlier run left out, warns in the report), and
  only when the whole run succeeded makes the staged ranges the hand's `joint_ranges.yaml`. The plate
  turns at 30°/s with no wait after its moves and the hand at 45°/s (config.yaml `hand_study`, the
  hand run's own; the rig sweep keeps its own).
- orca-ui › Setup › Visual calibration, per hand: "Mount the hand" (park, swap the tower for the hand,
  torque off) → "Connect the hand" → **one button, "Calibrate, measure, write, check"** (~50 min):
  orca_core's normal motor calibration (always, the hand on the plate) → the measurement (`run_hand`,
  ~35 min: 58 + 26 poses at ~22 s a pose with 5 stops) → Write to board (read back; skipped, saying why,
  without a firmware checkout or on a board that keeps no calibration) → a ~8 min camera check → a big
  window with the results and what to do
  next. A failed step stops the rest and says which and why. Stop and E-STOP end the chain and its
  running step (the run's whole process group, torque off; a board write already writing is left to
  end, about a second). Every step works on the hand the chain was started for: another hand connected
  ends it. The motor calibration must calibrate every finger joint. After the measurement the hand
  reconnects, so its new ranges are in force. A hand passes only with every joint measured and its
  board written. The window at the end says PASSED, SET ASIDE (joints not measured), BOARD NOT WRITTEN
  (the write was skipped; how to fix it), FAILED (which step, why) or STOPPED.
  Each step also has its own button after the one button: Calibrate, Measure, Results, Write to
  board, Check with the cameras. While a run is active, the rig controls it doesn't use answer 409.
- **A successful run** (for now): it finished (not stopped, no error, not cut by its deadline, its night
  exited 0) and at least one joint passed the fit's coverage check (`MIN_SPAN`). `run_hand.finish`
  decides it once, at the run's end, and records it in the run's `run.yaml` (`successful`, `why`)
  before the run's ranges become the hand's (a failure to make them so rewrites it as not successful);
  everything else (the command line, the console, Write to board, the check) reads that. A run without
  a verdict is still running while its `run_hand` process (`runner_pid`) lives, killed before its verdict
  once it is gone, or, naming no process, "measured before verdicts were recorded: measure again" (its
  files are never taken for a verdict). Every joint
  that passed is recorded and written; the window names the joints that did not and says to set the
  hand aside. No re-run of missing joints. `run_hand` exits 0 only for a successful run.
- **Write to board** writes only ranges a successful run of this hand recorded (`joint_ranges.yaml`'s
  source names the rig and the run; the run's files must say it succeeded and hold exactly those
  ranges). A hand with no measured ranges here writes its calibration only. Ranges on the board chosen
  after this computer's (they are the ones in force) are replaced only when the operator confirms the
  warning; the ranges written then are chosen now, on the board and in the file. Every write puts each
  unit's dates on the board (section 17). The line under the
  button says what the board held when last read and where that comes from: read at this connect, the
  copy last read (`board.bin`, with its date), or unreadable at connect (the write reads it first); the
  board is never asked while the hand holds its port. `scripts/calibrate.py` writes the calibration
  only and keeps the board's ranges. `python -m hand_study.write_board` says how the write ended
  (written, not written and why, stopped, E-STOP) and refuses to start with the torque on.
- **The check** (`run_hand --check`, of a successful measurement of the hand only): a run folder of its
  own naming the measurement, the calibration in force archived, a baseline pose, then the 12 check
  poses of the held-out set (every joint exercised), commanded at the same shares of the ranges as the
  measurement's held-out block. Per joint, its RMS with the ranges in force must be at most the
  measurement's own RMS on the same poses (paired) plus its margin (`scoring.CHECK_MARGIN_DEG`,
  +0.5° wrist ... +3.45° pinky_mcp, from five runs that repeated the same held-out poses: about
  0.1 % false fails a joint, 1.7 % over the 17); a joint over its limit is
  checked once more on new photos and fails only twice; a joint with fewer than 6 values is reported
  as not measured, never failed. 10 of the 12 poses must be solved well (a pose that is not is taken
  again once). It also fails when the ranges in force are not the measurement's. (In the one button a
  read-back that differs fails the write before it.) The margins are provisional until repeat checks
  on the rig measure them.
- Your extras (Study tab, study maps, ghosts, sandbox, live estimate) are kept but hidden: start
  `orca-ui --research-ui` to get them back.

## Setup

1. **Checkouts, side by side in one folder:** orca_core and orca_ui on `internal/rig-calibration`,
   orca_firmware on `internal/board-calibration-store` (optional, for board writes), orcahand_description
   on main. Elsewhere: set `ORCA_UI`, `ORCA_FIRMWARE_REPO`, `ORCAHAND_DESCRIPTION`.
2. **Install:** `uv` and node (`brew install uv node`), then from orca_core run
   `experiments/visual_calibration/setup_rig.sh`. It makes orca_ui's environment on Python 3.12 with
   orca_core's `rig` extra (OpenCV with aruco, torch, transformers and what BiRefNet needs), points orca_ui
   at this orca_core (`./dev local`), downloads the BiRefNet weights (~450 MB), runs orca_firmware's
   `./setup.sh` (`--no-firmware` skips it), checks uvcc and Rosetta, and ends with the doctor. Run it
   again whenever: it only does what is missing.
3. **Doctor:** from `orca_core/experiments/visual_calibration`, run
   `../../../orca_ui/.venv/bin/python -m visual_calibration.doctor`. It checks all of this and the rig's
   hardware, and prints the fix for each problem. It opens nothing and downloads nothing. The console shows
   the same checks in a "Check this computer" card on the first rig step. Repeat until every check is
   green; the hardware checks only turn green once the cameras, turntable and hand are plugged in.
   **Every `python` below means orca_ui's `.venv/bin/python`, run from `orca_core/experiments/visual_calibration`.**
   Running `uv sync` in orca_ui removes the rig extra: re-run `setup_rig.sh` after it.
4. **Cameras:** two Logitech BRIOs (046d:085e), each with its own serial. Plug both in, close any
   camera app such as Logi Tune, then run `python -m visual_calibration.sweep --assign-cameras`. It
   writes each camera's serial into the rig's own `~/.orca/rigs/<rig id>/rig.yaml` (its keys
   lie over the tracked config.yaml; the doctor's `rig_local` check lists them). Which is A and
   which B is a guess until "Check cameras" passes with the tower on the plate; if it says the cameras
   are swapped, run `... --assign-cameras --swap`. Each camera must show USB 3 (5 Gb/s) in the doctor's
   `usb_cameras` check: a USB-C cable that only carries USB 2 gives 480 Mb/s — swap it.
5. **Start the console:** `experiments/visual_calibration/rig-console.sh` (orca-ui with the rig's paths
   set). The banner's `core` line must show the local checkout.
6. **The tube:** check the J/K tile letters. orca_files `set.yaml` and the rig config disagree on which
   letter the tile with marker ids 36–47 has.

## The test, in order

0. Firmware first, if board writes are part of the test: run the bench test in orca_firmware's
   `HANDOVER.md` on a spare board, then flash the test hand's board to FW 4 with `upload.sh`, after
   Diego's OK. Skip this to test only the rig and the measurement.
1. `rig-console.sh` with the hand plugged in → Setup › Visual calibration → "Check this computer" is
   green → "Check cameras" passes.
2. Rig steps 1a and 1b with both cameras, then save to rig. Check that the result lands in
   `~/.orca/rigs/<rig id>/`.
3. Swap the tower for the hand ("Mount the hand": park, torque off), then "Connect the hand".
4. Dry run: `python -m hand_study.run_hand --dry` (from `experiments/visual_calibration`, with orca-ui
   running and the hand connected). It builds the run and lists its steps; nothing moves.
   `python -m hand_study.run_hand --check --dry` does the same for the check, once a run succeeded.
5. In the console: "Calibrate, measure, write, check" (~50 min). The window at the end shows per-joint
   ranges, the joints not measured, the board written and read back (or why not), the check's numbers
   beside the run's own, and the next action. Send a photo of it.
6. E-STOP mid-block, and Stop during the calibration and mid-plate-move: the chain says stopped, no
   process left (`ps -g <pgid>`), hand and plate limp. Quit orca-ui with one Ctrl+C, never two: the run
   is killed and torque goes off.
7. Each step on its own, from the console (its own button) and from the command line:
   - calibrate: the console's Calibrate step;
   - measure: `python -m hand_study.run_hand`;
   - write: `python -m hand_study.write_board [--replace-newer]` (through orca-ui; exits 0 when
     written and read back as written);
   - check: `python -m hand_study.run_hand --check [RUN_FOLDER]` (default: the hand's newest
     successful run).
8. With the board on FW 4 and an orca_firmware checkout found, then orca-ui restarted:
   - the one button's write → the read-back confirms;
   - Write to board again on its own: the line under it says what the board holds;
   - unplug and replug: the ranges are still in force;
   - start orca-ui with a fresh `ORCA_HOME` (a new folder): nothing is copied; the hand menu says the
     calibration and the ranges are in force from the board, with their dates; "use this computer's"
     appears only once this computer has its own (e.g. after Calibrate, which builds on the board's
     calibration and keeps it as the one to go back to).

**Note:** a run makes its ranges the hand's `~/.orca/hands/<hand id>/joint_ranges.yaml` on this computer
only when it succeeded; a failed run leaves the hand's file as it was (its ranges stay in the run's
`proposed/joint_ranges.yaml`). They are in force from the next connect (the console reconnects the
hand after a successful run) unless the board's were chosen later. Only a successful run's ranges go
onto the board.

## Please confirm or report back

- The run's defaults: segmenter `birefnet`, 2 workers, 3 h deadline (`run_hand --help`).
- Quality gate: for now a joint gets a measured range if the fit's coverage check (`MIN_SPAN`) passes.
  Diego still decides the real gate.
- Unverified on the rig:
  - OpenCV's camera order with the MacBook's own camera present;
  - how long the preflight takes;
  - whether camera B sees enough tiles at the park angle;
  - how far the solves lag behind collection against the 3 h deadline.
- The check: 12 poses, per joint against the measurement's RMS on the same poses plus a margin, in about 8
  minutes: do the margins hold on another hand?
- Send back the run folder's `proposed/accuracy.json`, `hardstops.json`, the check's run folder's
  `proposed/check.json` and the runs' logs.

## When a step fails

1. Run the doctor again and fix what it names.
2. Read the console's terminal output and the run's log (`runs/<hand id>/<date-time>/` in the rig folder).
3. Fix it on the branch with a test where possible, then repeat the step.
4. If the fix would change how the rig or the flow works (not only a bug), stop and ask Diego.

## Tests

From the orca_core checkout. Set `HOME` and `ORCA_HOME` to a scratch folder so tests never touch the
real `~/.orca`:
- `pytest -q` for the package;
- `PYTHONPATH=.:experiments/visual_calibration pytest -q -o addopts="" experiments/visual_calibration/tests`
  for the rig.

Known failures, not caused by this work:
- `test_rig_config::test_save_calibration_keeps_history`, already failing on `visual-calibration`;
- `test_tile_detector_finds_a_rendered_tile` (OpenCV, 0.5 px);
- `test_live_fit::test_joints_palm_on` (tolerance).

orca_ui: `pytest -q` with `ORCA_RIG_AUTODETECT=0`.

Working on this branch: commit on `internal/rig-calibration`; never merge into main.
