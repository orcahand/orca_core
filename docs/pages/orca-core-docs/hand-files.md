# Where a hand's files live

A model's `config.yaml` describes every hand of that model and is only ever read. What is measured on, or recorded
about, one physical hand is kept in that hand's own folder on your computer:

```
~/.orca/                              (set ORCA_HOME to put it elsewhere)
  hands/<hand id>/
    hand.yaml                         which hand this is: id, serials and board ids seen, model, nickname, first and last seen
    calibration.yaml                  the motor calibration: what the last one measured, when, and its sequence number
    calibration.previous.yaml         the calibration before it, so one calibration can be undone
    touch_zero.yaml                   the tactile zero (optional; older versions kept it in calibration.yaml)
    touch_zero.previous.yaml          the zero it replaced, or that lost to it
    joint_ranges.yaml                 joint ranges measured on this hand (optional)
    setup.yaml                        the latest setup record of each kind (slack test, sweep, travel baseline, ...)
    board.bin                         the store last read off the hand's board (what it holds, in force where it wins)
    archive/<kind>/<name>.yaml        older setup records and every sweep's full data, one file per record
```

Nothing is written into the installed package or beside a model's `config.yaml`.

## Which folder a hand gets

The hand's controller board is asked who it is when the hand connects. Its serial names the folder; a board with no
serial yet uses its own board id, and that folder is renamed to the serial once the board reports one. A board whose
firmware is too old to report an identity is filed under `usb-<its USB serial number>`, with a warning to update the
firmware. A hand on a plain USB adapter, which reports nothing, is filed under `noboard-<model>`: every such hand of one model shares that
folder. A controller board that does not say who it is (asked three times) fails the connect with "reconnect the
hand" rather than being filed there. Mock hands use a temporary folder and never touch `~/.orca`.

In Python, `hand.hand_id` and `hand.hand_dir` say which folder a connected hand uses. Before it connects, a hand has no
folder and no calibration loaded. Pass `calibration_path=` to `load_hand()` or `OrcaHand()` to read and write one
specific calibration file instead; the hand's other files still go to its folder. A calibration file from orca_core
0.13 or older can be named this way and is read correctly, but once this version writes to it, it no longer holds
joint-to-motor ratios (they are worked out at load now), so an older orca_core reading it afterwards treats the hand as
uncalibrated and calibrates it again.

## Calibration

`calibration.yaml` stores measurements only: motor limits, measured motor travel and drive currents, and (on hands that
have them) encoder anchors. The joint-to-motor ratio is worked out from the motor limits and the joint ranges in force
each time the file is loaded, so a calibration made before a change of joint ranges still maps every joint correctly.
Each joint also records which motor and directions its limits were measured with; if the model's motor mapping has
changed since, those joints read as uncalibrated until you calibrate them again.

A new calibration keeps the one it replaces as `calibration.previous.yaml`, unless that one is a run stopped before it
finished, which is simply replaced. `hand.restore_previous_calibration()` swaps
the two back, and `hand.calibration_info` gives the file in use, its `calibrated_at` and `sequence`, and the previous
one's. A calibration run says which file it wrote. The tactile zero is a unit of its own, in `touch_zero.yaml`:
restoring the previous calibration leaves the zero in force as it is, and a zero that is replaced (or loses to
another) is kept as `touch_zero.previous.yaml`, never dropped. `calibration.yaml` still holds the zero in force in
its touch keys, as a copy for orca_core 0.14, which reads it there (`touch_zero_mirror` says which zero they
mirror). Touch keys that are not that copy were written by an older orca_core: in a file from before
`touch_zero.yaml` they are an undated zero (older than any dated one); written after it (0.14 zeroing the hand
again, or resetting its zero) they are dated by when `calibration.yaml` was written, and win or lose by the rule
below. Keys dated by the file move into `touch_zero.yaml` at the next connect, keeping that date; undated ones the next
time either file is written. Neither is written over by the copy.

## Which version is in force: the newest chosen

A hand has three units, each measured and replaced whole: the motor calibration (`calibration.yaml`), the touch zero
(`touch_zero.yaml`) and the joint ranges (`joint_ranges.yaml`). Each version of a unit has two dates: when it was
measured, and when it was last *chosen*: measured, restored by an undo, kept over the board's, chosen from the board,
or written over a newer one on the board. A file keeps them as its own measured date and `chosen: {at, measured_at,
how}`; a file without that mark, or one whose mark names another measurement (an older orca_core rewrote the file),
was chosen when it was measured.

The hand's board keeps one version of each unit too, with their dates (store section 17). A board written by an older
orca_core dates its calibration by when it was made and its ranges by when they were measured; its touch zero is
undated.

When the hand connects, per unit, the version chosen later is in force: this computer's or the board's. A version beats
none, a dated one beats an undated one, and a tie goes to this computer. Nothing is copied from the board: a version in
force from the board is used from its store (`board.bin` is the copy last read, and stands in for a board whose
store cannot be read at connect), and copied into this computer's file when it is changed (for example its ROM
frame) or a new calibration starts (which builds on it and keeps it as the one to go back to). A date more than a
day ahead of this computer's clock is not believed: it is logged and that version counts as undated; a version
chosen here (a new calibration, "use this computer's") is dated a second after a board version dated ahead within
that day. A cleared touch zero is a version too, and travels through the board as one.

`hand.units_info` says per unit which version is in force (`"computer"` or `"board"`) and the dates of both, and
`hand.choose_version(unit, "computer" | "board")` makes one of them the one in force by choosing it now (the board's
is remembered in `hand.yaml` for exactly that version, never copied). `hand.calibration_info["stored_on"]` and
`hand.joint_ranges_info["stored_on"]` say `"file"` or `"board"`; `hand.touch_zero_in_force()` gives the zero to apply.
A new calibration made while the board's was in force keeps the board's as the one `restore_previous_calibration()`
brings back.

The board is written at the end of a finished `scripts/calibrate.py` run on a real hand, and by the rig console's
guarded write, on a computer with an `orca_firmware` checkout (set `ORCA_FIRMWARE_REPO`, or keep it beside
`orca_core`). Each unit goes on the board as the version in force here, with its dates.

## Hardware version

The board's hardware version is used when it reports one. `--hardware-version` (or `hand.set_hardware_version()`)
overrides it for the current run only; it is never saved. A `hardware_version:` written into a `config.yaml` is used
only for a hand whose board reports none (a hand on a plain USB adapter). When the board reports a different version
than the config pins, the board's is used and the log says so.

## Ports

A motor port you name (`port:` in a config, or `--motor-port`) is the only one tried: if no motor answers there,
connecting fails rather than finding another hand. Leave `port: auto` to have it detected.

## Upgrading from orca_core 0.13 or older

Older versions kept `calibration.yaml`, `setup.yaml`, `local_config.yaml` and tensioning records beside the model's
`config.yaml`. They are not read, moved or deleted. When a hand first connects they are named in the log, and listed
in `hand.legacy_files` until a front-end has shown the notice (`hand.dismiss_legacy_files()`).

So the first time you use a hand after upgrading, it is uncalibrated: its new folder has no calibration yet (unless its
board holds one, which is then in force). Calibrate it once. Anything that calls `hand.init_joints()`, orca_teleop
included, does this on its own: `init_joints()` runs a calibration whenever the hand is not calibrated, so expect the
hand to move through its calibration the first time you start it.

## Using a hand with orca_core 0.14 too

0.14 ignores `touch_zero.yaml`, the `chosen` marks and the board's section 17. It reads the zero in force from
`calibration.yaml`'s touch keys, and its board writes carry it. A hand that has no `calibration.yaml` there gets the
board's copied on its first connect, as 0.14 always did. A zero or a calibration made with 0.14 is dated here by when
it was made. Known limit until this lands on main: undoing a calibration with 0.14 carries this version's choice mark
onto the restored file, where it no longer matches, so this version dates the restored calibration by when it was
measured, and a board calibration chosen later wins over it again.
