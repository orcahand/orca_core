# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""Put a hand's calibration onto the hand's own board.

orca_core owns the store format (:mod:`orca_core.board_store`) but not the
serial write, which lives with the firmware it talks to: the bench tool in
orca_firmware. That repo ships with neither orca_core nor a hand, so this is
best-effort by design -- on a computer without it nothing is written and the
hand's calibration stays where it always is, in the hand's folder.

scripts/calibrate.py pushes after a successful run on a real hand, and the rig
console's board write after a successful measurement of the hand.

The identity on the board is carried into every write. It lives in the same
store as the calibration, so a blob packed without it would make the board
forget which hand it is. So are joint ranges measured on the hand (section 16):
what the board already holds, so a recalibration never erases ranges measured
elsewhere; only the rig console's guarded write (``with_file_ranges``) puts the
hand's ``joint_ranges.yaml`` in their place.

Each unit goes on the board as the version in force on this computer
(:mod:`orca_core.hand_units`: the motor calibration and the touch zero from this
computer's files, or the board's own when it was chosen later), with its dates
in section 17, written on every push.
"""

import logging
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from types import SimpleNamespace
from pathlib import Path
from typing import Any, Mapping, Optional

from . import board_store, calibration_store, hand_store, hand_units
from .board_store import BoardIdentity
from .constants import ORCA_ID_PROBE_BAUDRATE

logger = logging.getLogger(__name__)

FIRMWARE_REPO_ENV = "ORCA_FIRMWARE_REPO"
TOOL_RELATIVE_PATH = Path("tools") / "bench" / "cal_store.py"

# Nothing here reflashes the board, so its application is already up; this only
# covers one busy finishing the reply it was in the middle of.
RESTORE_WAIT_S = 5


@dataclass(frozen=True)
class PushResult:
    """What became of a push. ``written`` False is a normal outcome."""

    written: bool
    reason: str = ""
    sequence: Optional[int] = None
    size: Optional[int] = None
    blob: Optional[bytes] = None
    # When the board's ranges were measured, if after the file's: why a push was
    # refused (``written`` False), or what an overriding push replaced.
    newer_on_board: Optional[str] = None


def firmware_tool() -> Optional[Path]:
    """The firmware repo's store tool, if this machine has a checkout.

    ``ORCA_FIRMWARE_REPO`` points at one explicitly and is then the only place
    looked; otherwise a checkout beside orca_core is used, which is how the
    sibling repos sit on a dev machine. None when there is none -- the ordinary
    case for an installed wheel.
    """
    tool = firmware_checkout() / TOOL_RELATIVE_PATH
    return tool if tool.is_file() else None


def firmware_checkout() -> Path:
    """Where the orca_firmware checkout is looked for: ``ORCA_FIRMWARE_REPO``, else beside orca_core."""
    pinned = os.environ.get(FIRMWARE_REPO_ENV)
    if pinned:
        return Path(pinned)
    # orca_core/orca_core/board_push.py -> the checkout's parent
    return Path(__file__).resolve().parents[2] / "orca_firmware"


def _missing_tool_reason() -> str:
    """Why there is no tool: no checkout where one was looked for, or one without the store tool."""
    where = firmware_checkout()
    if not where.is_dir():
        return f"no orca_firmware checkout at {where}"
    return f"the orca_firmware checkout at {where} has no {TOOL_RELATIVE_PATH.as_posix()}"


# How often the board is asked who it is before a write is refused.
INFO_ATTEMPTS = 3


@dataclass(frozen=True)
class BoardContents:
    """What a write must carry forward from the board, and the sequence to beat."""

    identity: BoardIdentity
    sequence: int                        # 0: the board said it holds nothing
    joint_ranges: Optional[dict] = None  # section 16 of the store it holds
    store_unreadable: bool = False       # it holds a store that could not be read
    units: Optional[dict] = None         # section 17: the dates of each unit it holds


def board_contents(port: str, timeout: float = 0.2) -> BoardContents:
    """The identity to carry forward, the sequence to beat, and the joint ranges
    the board's store holds.

    The identity is read from the board's own store when it has one, else from
    what the board reports about itself, so a board written for the first time
    still keeps its identity.

    Raises:
        OSError: the board never said what it holds, or who it is: a write
            then could go out under a sequence the board ignores, or make
            it forget which hand it is.
    """
    import serial

    from . import board_store_link
    from .hardware.sensing.serial_discovery import probe_orca_info_over_link

    identity = None
    joint_ranges = None
    units = None
    unreadable = False
    with serial.Serial(port, baudrate=ORCA_ID_PROBE_BAUDRATE, timeout=timeout,
                       exclusive=True) as link:
        answered, metadata = board_store_link.query_metadata(link)
        if not answered:
            raise OSError("the board did not say what calibration it holds")
        sequence = metadata.sequence if metadata is not None else 0
        if metadata is not None:
            try:
                blob = board_store_link.read_store_over_link(link, metadata)
                store = board_store.unpack(blob)
                identity, joint_ranges, units = store.identity, store.joint_ranges, store.units
            except Exception as exc:
                unreadable = True
                logger.debug("could not read the store on %s: %s", port, exc)
        for _ in range(INFO_ATTEMPTS):
            if identity is not None and identity.provisioned:
                break
            info = probe_orca_info_over_link(link)
            if info is not None:
                identity = BoardIdentity(
                    side=info.side,
                    hw_version=info.hw_version,
                    config=info.config,
                    serial=info.serial,
                )
    if identity is None:
        raise OSError("the board did not say which hand it is")
    return BoardContents(identity, sequence, joint_ranges, unreadable, units)


def board_serves(port: str, blob: bytes, timeout: float = 0.2) -> bool:
    """Whether the board on ``port`` now serves ``blob`` as its store."""
    import serial

    from . import board_store_link
    from .board_store import crc16

    with serial.Serial(port, baudrate=ORCA_ID_PROBE_BAUDRATE, timeout=timeout,
                       exclusive=True) as link:
        _, metadata = board_store_link.query_metadata(link)
    return (metadata is not None and metadata.length == len(blob)
            and metadata.crc == crc16(blob))


def push(
    hand_id: str,
    port: str,
    calibration: Mapping[str, Any],
    joint_ranges: Optional[Mapping[str, Any]] = None,
    replace_newer: bool = False,
    units: Optional[Mapping[str, Optional["hand_units.Version"]]] = None,
    board_choices: Optional[Mapping[str, Any]] = None,
) -> PushResult:
    """Write ``calibration`` onto the board on ``port``, keyed as ``hand_id``.

    ``joint_ranges`` (what a ``joint_ranges.yaml`` holds) replaces the ranges
    on the board, unless the board's were chosen later (their dates: section 17,
    else when they were measured; ``board_choices``: board versions chosen on
    this computer): then nothing is written (``newer_on_board`` says when they
    were measured), unless ``replace_newer``, the operator's explicit choice to
    replace them anyway, which chooses the ones written now. ``None`` keeps the
    ones the board holds, unchanged, with their dates, and refuses a board
    whose store cannot be read, whose ranges would otherwise be lost.
    ``units``: the dates of the motor calibration and the touch zero written
    (``calibration`` holds both), for section 17.

    The port must be free: the tool opens it itself, so this runs once the hand
    has let go of it. Nothing here raises -- a hand whose board could not be
    written is still a calibrated hand, and the reason comes back in the
    result for the caller to report.
    """
    tool = firmware_tool()
    if tool is None:
        return PushResult(False, _missing_tool_reason())

    try:
        held = board_contents(port)
    except Exception as exc:
        # A locked port means the hand itself still has it: the tool opens the
        # port too, so the write waits until the hand has let go.
        if "lock" in str(exc).lower() or "unavailable" in str(exc).lower():
            return PushResult(
                False, "the hand is still using its port; the board can be "
                       "written once the hand has disconnected")
        return PushResult(False, f"the board on {port} did not answer ({exc})")

    if joint_ranges is None and held.store_unreadable:
        return PushResult(
            False, f"the calibration store on the board on {port} could not be read, so the "
                   "joint ranges it may hold could not be kept; nothing was written")
    newer = ((held.joint_ranges or {}).get("measured_at") or "an unknown date") \
        if newer_on_board(held.joint_ranges, joint_ranges, held.units, board_choices) else None
    if newer and not replace_newer:
        return PushResult(False, _newer_on_board(held.joint_ranges, joint_ranges, held.units, board_choices),
                          newer_on_board=newer)
    if newer:
        logger.warning("replacing the joint ranges on the board on %s, measured %s, with older "
                       "ones (%s): the operator chose to", port, newer, joint_ranges.get("measured_at"))
    versions = {unit: v for unit, v in (units or {}).items() if unit != hand_units.RANGES}
    if joint_ranges is None:
        versions[hand_units.RANGES] = _board_ranges_version(held.joint_ranges, held.units, board_choices)
    else:
        mine = hand_units.file_version(joint_ranges, "measured_at", "this computer's joint ranges")
        versions[hand_units.RANGES] = (hand_units.Version(mine.measured_at, hand_store.now_iso(),
                                                          hand_units.HOW_OVERRIDE) if newer else mine)
    sequence = held.sequence
    try:
        blob = board_store.pack(
            calibration, identity=held.identity, sequence=sequence + 1,
            joint_ranges=held.joint_ranges if joint_ranges is None else joint_ranges,
            units=hand_units.stamps_for_board(versions))
    except board_store.BoardStoreError as exc:
        return PushResult(False, f"this calibration cannot be stored on a board ({exc})")

    # The tool reads the blob for this name out of the directory it is given.
    with tempfile.TemporaryDirectory(prefix="orca-board-push-") as directory:
        (Path(directory) / f"{hand_id}.bin").write_bytes(blob)
        command = [
            sys.executable, str(tool), "--dir", directory,
            "restore", "--port", port, "--board-id", hand_id,
            "--wait", str(RESTORE_WAIT_S),
        ]
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=120)
        except (OSError, subprocess.SubprocessError) as exc:
            return PushResult(False, f"the firmware tool would not run ({exc})")

    if done.returncode != 0:
        detail = (done.stderr or done.stdout or "").strip().splitlines()
        return PushResult(
            False,
            detail[-1] if detail else f"the firmware tool failed ({done.returncode})")
    try:
        served = board_serves(port, blob)
    except Exception as exc:
        return PushResult(False, f"what the board holds now could not be read back ({exc})")
    if not served:
        return PushResult(False, "the board does not serve the calibration just written",
                          newer_on_board=newer)
    return PushResult(True, sequence=sequence + 1, size=len(blob), blob=blob, newer_on_board=newer)


def _board_ranges_version(on_board, on_board_units=None, choices=None) -> Optional["hand_units.Version"]:
    store = SimpleNamespace(calibration={}, joint_ranges=on_board, units=on_board_units)
    return hand_units.board_versions(store, choices)[hand_units.RANGES]


def newer_on_board(on_board: Optional[Mapping[str, Any]],
                   replacing: Optional[Mapping[str, Any]],
                   on_board_units: Optional[Mapping[str, Any]] = None,
                   choices: Optional[Mapping[str, Any]] = None) -> bool:
    """Whether the board's ranges ``on_board`` were chosen after ``replacing``
    (both as a ``joint_ranges.yaml`` holds them; ``on_board_units``: the board
    store's section 17, ``choices``: board versions chosen on this computer;
    without either, each was chosen when it was measured). A missing range,
    or an undated one on the board, is never newer."""
    board = _board_ranges_version(on_board, on_board_units, choices)
    if not (replacing or {}).get("joint_roms") or board is None or board.chosen_at is None:
        return False
    mine = hand_units.file_version(replacing, "measured_at", "this computer's joint ranges")
    return hand_units.winner(mine, board) == hand_units.BOARD


def _newer_on_board(on_board: Optional[Mapping[str, Any]],
                    replacing: Optional[Mapping[str, Any]],
                    on_board_units: Optional[Mapping[str, Any]] = None,
                    choices: Optional[Mapping[str, Any]] = None) -> Optional[str]:
    """Why ``replacing`` may not replace the board's ranges: they were chosen
    later. The operator may override it (``push(replace_newer=True)``)."""
    if not newer_on_board(on_board, replacing, on_board_units, choices):
        return None
    board = _board_ranges_version(on_board, on_board_units, choices)
    mine = hand_units.file_version(replacing, "measured_at", "this computer's joint ranges")
    chosen = (f", chosen {board.chosen_at}" if board.chosen_at != board.measured_at else "")
    return (f"the joint ranges on the board were measured {on_board.get('measured_at')}{chosen}, after this "
            f"computer's joint_ranges.yaml ({mine.chosen_at or replacing.get('measured_at')}); nothing was "
            "written, so the newer ranges are kept")


def push_for_hand(hand, replace_newer: bool = False, with_file_ranges: bool = False) -> PushResult:
    """Write the versions of this hand's units in force onto this hand's board.

    Skipped, not failed, when there is nothing to write to: a hand on a plain
    adapter has no board. Call it once the hand has released its port. The
    board copy carries the motor calibration in force (this computer's
    calibration.yaml, or the board's own when it was chosen later: with its
    measurements, stamp and fingerprints, plus the ratios in force for readers
    that still expect them), the touch zero in force (touch_zero.yaml, an older
    calibration.yaml's touch keys, or the board's), each with its dates, and
    the joint ranges the board holds, unchanged. ``with_file_ranges`` puts the
    ranges in the hand's ``joint_ranges.yaml`` there instead (without one, the
    board keeps its own): only for the rig console's write, which checked that
    they are what a successful measurement of this hand recorded. See
    :func:`push` for when a push is refused, and ``replace_newer``.
    """
    if not hand.board_hand_id:
        return PushResult(False, "this hand has no board to keep a calibration on")
    port = getattr(hand.config, "port", None)
    if not port or port == "auto":
        return PushResult(False, "the port this hand answered on is not known")
    units = hand.units_info
    motor = units[hand_units.MOTOR]
    if motor["in_force"] == hand_units.BOARD and getattr(hand, "_motor_board_doc", None):
        document = dict(hand._motor_board_doc)
    else:
        document = calibration_store.read_document(hand.config.calibration_path)
    if not document.get("motor_limits"):
        return PushResult(False, "there is no calibration to write")
    document = {k: v for k, v in document.items() if k not in hand_units.TOUCH_ZERO_KEYS}
    touch = hand.touch_zero_in_force()
    document.update(touch["zero"])
    document["joint_to_motor_ratios"] = dict(hand.calibration.joint_to_motor_ratios_dict)

    def in_force(unit):
        u = units[unit]
        version = u["board"] if u["in_force"] == hand_units.BOARD else u["computer"]
        return hand_units.Version(**version) if version else None
    ranges = (hand_store.read_joint_ranges(hand.hand_dir, hand.config.joint_ids)
              if with_file_ranges and hand.hand_dir else {})
    choices = hand._board_choices() if hasattr(hand, "_board_choices") else {}
    result = push(hand.hand_id, port, document, joint_ranges=ranges or None,
                  replace_newer=replace_newer, board_choices=choices,
                  units={hand_units.MOTOR: in_force(hand_units.MOTOR),
                         hand_units.TOUCH: in_force(hand_units.TOUCH) if touch["in_force"] else None})
    if result.written:
        if ranges and result.newer_on_board:
            # The ranges written over newer ones are chosen now, here as on the board.
            stamps = board_store.unpack(result.blob).units or {}
            hand_units.choose_joint_ranges(hand.hand_dir, hand_units.HOW_OVERRIDE,
                                           at=(stamps.get(hand_units.RANGES) or {}).get("chosen_at"))
        hand._remember_board_store(result.blob)
    return result
