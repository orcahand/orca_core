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
hand's ``joint_ranges.yaml`` in their place. And so is every section of a type
this orca_core does not know (a newer writer's, ids 19 and up): each is packed
back exactly as the board holds it, or nothing is written when they no longer
fit beside the new calibration.

Each unit goes on the board as the version in force on this computer
(:mod:`orca_core.hand_units`: the motor calibration and the touch zero from this
computer's files, or the board's own when it was chosen later), with its dates
in section 17, written on every push.

A write is addressed to one board: the one the hand connected through, by the
board id (BID) it reported then. The board on the port is asked for its BID
here, just before the tool runs, and a port answering with another is not
written. The tool files the blob under that id; orca_firmware's FW 4 tool also
writes it only to a port answering ORCA_INFO? with it, which closes the moment
between that question and its write. The older tool only files it, so with it
the question here is the last check.

Every write that gets as far as reading the board is recorded in the hand's
folder (:mod:`orca_core.board_dumps`): the store the board held before, the one
sent, and the one it serves after, byte for byte, with where the write came from
(``source``) and how it ended. The store before is the one this write reads
anyway, and the one after is read on the same open port as the check that the
board serves what was sent, only when it does. A record that cannot be kept
never stops or fails the write.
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

from . import board_dumps, board_store, calibration_store, hand_store, hand_units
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
    # The folder that records this write (orca_core.board_dumps), None when none was
    # made (refused before the board was read, or the folder could not be made), and
    # what could not be recorded in it.
    dump: Optional[str] = None
    dump_errors: tuple = ()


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
    board_id: Optional[str] = None       # the BID it answers ORCA_INFO? with (upper case)
    # The sections of types this orca_core does not know, to carry over as they are.
    unknown_sections: tuple = ()
    raw: Optional[bytes] = None          # the store as read, byte for byte (None: none, or unreadable)
    metadata: Optional[Any] = None       # what the board reported about it (board_store_link.StoreMetadata)
    read_error: Optional[str] = None     # why a store it holds could not be read


def board_contents(port: str, timeout: float = 0.2) -> BoardContents:
    """The identity to carry forward, the sequence to beat, the joint ranges
    the board's store holds, and the board id it answers with.

    The identity is read from the board's own store when it has one, else from
    what the board reports about itself, so a board written for the first time
    still keeps its identity. The board id is always what the board reports
    (``None`` when it never answered ``ORCA_INFO?`` or names no BID).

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
    unknown = ()
    unreadable = False
    raw = None
    read_error = None
    board_id = None
    answered_info = False
    with serial.Serial(port, baudrate=ORCA_ID_PROBE_BAUDRATE, timeout=timeout,
                       exclusive=True) as link:
        answered, metadata = board_store_link.query_metadata(link)
        if not answered:
            raise OSError("the board did not say what calibration it holds")
        sequence = metadata.sequence if metadata is not None else 0
        if metadata is not None:
            try:
                blob = board_store_link.read_store_over_link(link, metadata)
                raw = blob
                store = board_store.unpack(blob)
                identity, joint_ranges, units = store.identity, store.joint_ranges, store.units
                unknown = store.unknown_sections
            except Exception as exc:
                unreadable = True
                read_error = f"{type(exc).__name__}: {exc}"
                logger.debug("could not read the store on %s: %s", port, exc)
        for _ in range(INFO_ATTEMPTS):
            if answered_info and identity is not None and identity.provisioned:
                break
            info = probe_orca_info_over_link(link)
            if info is None:
                continue
            answered_info = True
            if info.board_id:
                board_id = info.board_id.upper()
            if identity is None or not identity.provisioned:
                identity = BoardIdentity(
                    side=info.side,
                    hw_version=info.hw_version,
                    config=info.config,
                    serial=info.serial,
                )
    if identity is None:
        raise OSError("the board did not say which hand it is")
    return BoardContents(identity, sequence, joint_ranges, unreadable, units, board_id, unknown,
                         raw=raw, metadata=metadata, read_error=read_error)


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


@dataclass(frozen=True)
class ReadBack:
    """What the board serves after a write: whether it is what was sent (``served``),
    what it reported (``metadata``), and the store read in full (``raw``; only when it
    serves what was sent; ``error``: why that read failed)."""

    served: bool
    metadata: Optional[Any] = None
    raw: Optional[bytes] = None
    error: Optional[str] = None
    differs: bool = False                # read in full, the bytes differ from what was sent


def board_read_back(port: str, blob: bytes, timeout: float = 0.2) -> ReadBack:
    """Whether the board on ``port`` now serves ``blob`` (:func:`board_serves`), and, on
    the same open port, the store it serves, read in full, when it does. Only the board
    just written is read in full: a board serving another store may not be it. The full
    read never changes whether it serves ``blob``, except that bytes read back that
    differ from it (a CRC that matched by chance) mean it does not."""
    import serial

    from . import board_store_link
    from .board_store import crc16

    raw = error = None
    with serial.Serial(port, baudrate=ORCA_ID_PROBE_BAUDRATE, timeout=timeout,
                       exclusive=True) as link:
        _, metadata = board_store_link.query_metadata(link)
        served = (metadata is not None and metadata.length == len(blob)
                  and metadata.crc == crc16(blob))
        if served:
            try:
                raw = board_store_link.read_store_over_link(link, metadata)
            except Exception as exc:
                error = f"{type(exc).__name__}: {exc}"
    differs = raw is not None and raw != blob
    return ReadBack(served and not differs, metadata, raw, error, differs)


def push(
    hand_id: str,
    port: str,
    calibration: Mapping[str, Any],
    joint_ranges: Optional[Mapping[str, Any]] = None,
    replace_newer: bool = False,
    units: Optional[Mapping[str, Optional["hand_units.Version"]]] = None,
    board_choices: Optional[Mapping[str, Any]] = None,
    board_id: Optional[str] = None,
    source: Optional[Mapping[str, Any]] = None,
    hand_dir: Optional[os.PathLike] = None,
    dump: Optional["board_dumps.BoardWriteDump"] = None,
) -> PushResult:
    """Write ``calibration`` onto the board on ``port``: the board of hand
    ``hand_id``, whose board id (BID) is ``board_id``.

    ``board_id`` is what the hand's board reported when the hand connected
    (``hand.board_id``), not what answers on ``port`` now: nothing is written
    without one, nor to a port whose board answers with another when asked
    here (FW 4's tool asks again right before its write).

    ``joint_ranges`` (what a ``joint_ranges.yaml`` holds) replaces the ranges
    on the board, unless the board's were chosen later (their dates: section 17,
    else when they were measured; ``board_choices``: board versions chosen on
    this computer): then nothing is written (``newer_on_board`` says when they
    were measured), unless ``replace_newer``, the operator's explicit choice to
    replace them anyway, which chooses the ones written now. ``None`` keeps the
    ones the board holds, unchanged, with their dates. A board whose store
    cannot be read is refused either way: what it holds would be lost.
    ``units``: the dates of the motor calibration and the touch zero written
    (``calibration`` holds both), for section 17.

    The port must be free: the tool opens it itself, so this runs once the hand
    has let go of it. Nothing here raises -- a hand whose board could not be
    written is still a calibrated hand, and the reason comes back in the
    result for the caller to report.

    Once the board is read, the write is recorded (:mod:`orca_core.board_dumps`)
    in ``dump``, by default a new record in ``hand_dir`` (else the folder of
    ``hand_id``, when this computer has one) saying ``source``: who writes and
    why. A ``dump`` given (push_for_hand's) already holds its source and folder,
    so ``source`` and ``hand_dir`` are then not used. The result's ``dump``
    names the record's folder.
    """
    if dump is None:
        dump = board_dumps.BoardWriteDump(hand_id, hand_dir, source)
    dump.note("replace_newer", bool(replace_newer))
    dump.note("joint_ranges_given", joint_ranges is not None)
    try:
        result = _push(hand_id, port, calibration, joint_ranges, replace_newer, units,
                       board_choices, board_id, dump)
    except BaseException as exc:
        if dump.started:
            dump.finish(PushResult(False, f"the write ended with an error: {type(exc).__name__}: {exc}"))
        raise
    return dump.finish(result)


def _push(hand_id, port, calibration, joint_ranges, replace_newer, units, board_choices, board_id,
          dump: "board_dumps.BoardWriteDump") -> PushResult:
    tool = firmware_tool()
    if tool is None:
        return PushResult(False, _missing_tool_reason())
    if not board_id:
        return PushResult(
            False, f"the board id of hand {hand_id}'s board is not known (its board did not report "
                   "one when the hand connected), so the write cannot be addressed to it; nothing "
                   "was written")
    board_id = board_id.upper()

    dump.start(port, board_id, tool)
    try:
        held = board_contents(port)
    except Exception as exc:
        dump.before(error=f"{type(exc).__name__}: {exc}")
        # A locked port means the hand itself still has it: the tool opens the
        # port too, so the write waits until the hand has let go.
        if "lock" in str(exc).lower() or "unavailable" in str(exc).lower():
            return PushResult(
                False, "the hand is still using its port; the board can be "
                       "written once the hand has disconnected")
        return PushResult(False, f"the board on {port} did not answer ({exc})")

    if held.board_id != board_id:
        # Another board's store is not this hand's to keep.
        dump.before(held, keep=False,
                    why_not_kept=f"the board on the port answers as {held.board_id or '(no board id)'}, "
                                 f"not {board_id}: its store is not this hand's to keep")
        return PushResult(
            False, f"the board on {port} answers as board {held.board_id or '(no board id)'}, not "
                   f"{board_id}, the board hand {hand_id} connected with; nothing was written")
    dump.before(held, save=False)            # saved with the store sent, just before the tool
    if held.store_unreadable:
        # What it holds (ranges, unit dates, a newer writer's sections) could not be carried forward.
        return PushResult(
            False, f"the calibration store on the board on {port} could not be read, so what it "
                   "holds (its joint ranges, the dates of each unit, sections a newer orca_core "
                   "wrote) could not be kept; nothing was written")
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
            units=hand_units.stamps_for_board(versions), carry=held.unknown_sections)
    except board_store.StoreFullError as exc:
        if held.unknown_sections and _fits_alone(calibration, held, sequence, joint_ranges, versions):
            kinds = ", ".join(map(str, sorted({raw.type_code for raw in held.unknown_sections})))
            return PushResult(
                False, f"this calibration does not fit on the board beside the data it already holds "
                       f"that this orca_core does not know (section type {kinds}), which a write must "
                       f"keep: {exc}; nothing was written")
        return PushResult(False, f"this calibration cannot be stored on a board ({exc})")
    except board_store.BoardStoreError as exc:
        return PushResult(False, f"this calibration cannot be stored on a board ({exc})")
    if held.unknown_sections:
        logger.info("carrying %d section(s) this orca_core does not know (type %s) over unchanged",
                    len(held.unknown_sections),
                    ", ".join(str(raw.type_code) for raw in held.unknown_sections))

    # The tool reads the blob for this board out of the directory it is given,
    # and (FW 4's) writes it only to a port answering as that board.
    with tempfile.TemporaryDirectory(prefix="orca-board-push-") as directory:
        (Path(directory) / f"{board_id}.bin").write_bytes(blob)
        command = [
            sys.executable, str(tool), "--dir", directory,
            "restore", "--port", port, "--board-id", board_id,
            "--wait", str(RESTORE_WAIT_S),
        ]
        _record_written(dump, blob, command, held, joint_ranges, sequence, calibration, replace_newer, newer)
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=120)
        except (OSError, subprocess.SubprocessError) as exc:
            dump.tool(command, error=f"{type(exc).__name__}: {exc}")
            dump.after(not_read="the firmware tool did not run, so the board was not read again")
            return PushResult(False, f"the firmware tool would not run ({exc})")
    dump.tool(command, done.returncode, done.stdout, done.stderr)
    if done.returncode != 0:
        # Not read again: a tool that failed may have found another board on the port.
        dump.after(not_read=f"the firmware tool failed ({done.returncode}), so the board was not read "
                            "again: the port may no longer be this board's")
        detail = (done.stderr or done.stdout or "").strip().splitlines()
        return PushResult(
            False,
            detail[-1] if detail else f"the firmware tool failed ({done.returncode})")
    try:
        read_back = board_read_back(port, blob)
    except Exception as exc:
        dump.after(error=f"{type(exc).__name__}: {exc}")
        return PushResult(False, f"what the board holds now could not be read back ({exc})")
    dump.after(read_back)
    if not read_back.served:
        return PushResult(False, "the board does not serve the calibration just written",
                          newer_on_board=newer)
    return PushResult(True, sequence=sequence + 1, size=len(blob), blob=blob, newer_on_board=newer)


def _record_written(dump, blob, command, held, joint_ranges, sequence, calibration, replace_newer, newer) -> None:
    """Record the store about to be sent and why (never raises: the record never stops the write)."""
    try:
        packed_ranges = (held.joint_ranges if joint_ranges is None else joint_ranges) or {}
        dump.written(
            blob, command=command, sequence_sent=sequence + 1,
            joint_ranges_from="kept from the board" if joint_ranges is None else "this computer's joint ranges",
            joint_ranges_measured_at=packed_ranges.get("measured_at"),
            joint_ranges_source=packed_ranges.get("source"),
            calibration=calibration_store.stamp_of(calibration), replace_newer=bool(replace_newer),
            newer_on_board=newer,
            carried_section_types=sorted({raw.type_code for raw in held.unknown_sections}))
    except Exception as exc:                       # the record never stops the write
        dump.error("written", exc)


def _fits_alone(calibration, held, sequence, joint_ranges, versions) -> bool:
    """Whether the store would fit without the sections carried over (so they are why it does not)."""
    try:
        board_store.pack(calibration, identity=held.identity, sequence=sequence + 1,
                         joint_ranges=held.joint_ranges if joint_ranges is None else joint_ranges,
                         units=hand_units.stamps_for_board(versions))
    except board_store.BoardStoreError:
        return False
    return True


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


def push_for_hand(hand, replace_newer: bool = False, with_file_ranges: bool = False,
                  source: Optional[Mapping[str, Any]] = None) -> PushResult:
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
    :func:`push` for when a push is refused, and ``replace_newer``. The write
    goes to the board this hand connected with (``hand.board_id``), and is
    recorded in the hand's folder (:mod:`orca_core.board_dumps`) with ``source``:
    who writes and why (the caller's: the rig run, the operation, ...).
    """
    if not hand.board_hand_id:
        return PushResult(False, "this hand has no board to keep a calibration on")
    port = getattr(hand.config, "port", None)
    if not port or port == "auto":
        return PushResult(False, "the port this hand answered on is not known")
    units = hand.units_info
    motor = units[hand_units.MOTOR]
    if motor["in_force"] == hand_units.BOARD and hand._motor_board_doc:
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
    folder = getattr(hand, "hand_dir", None)
    dump = board_dumps.BoardWriteDump(hand.hand_id, folder, source)
    ranges_file = _file_digest(folder, hand_store.JOINT_RANGES_FILE) if with_file_ranges and folder else None
    ranges = (hand_store.read_joint_ranges(hand.hand_dir, hand.config.joint_ids)
              if with_file_ranges and hand.hand_dir else {})
    dump.note("motor_calibration_in_force", motor["in_force"])
    dump.note("touch_zero_in_force", touch["in_force"])
    dump.note("with_file_ranges", bool(with_file_ranges))
    if ranges_file is not None:
        dump.note("joint_ranges_file", ranges_file)
    result = push(hand.hand_id, port, document, joint_ranges=ranges or None,
                  replace_newer=replace_newer, board_choices=hand._board_choices(),
                  board_id=getattr(hand, "board_id", None),
                  units={hand_units.MOTOR: in_force(hand_units.MOTOR),
                         hand_units.TOUCH: in_force(hand_units.TOUCH) if touch["in_force"] else None},
                  dump=dump)
    if result.written:
        if ranges and result.newer_on_board:
            # The ranges written over newer ones are chosen now, here as on the board.
            stamps = board_store.unpack(result.blob).units or {}
            hand_units.choose_joint_ranges(hand.hand_dir, hand_units.HOW_OVERRIDE,
                                           at=(stamps.get(hand_units.RANGES) or {}).get("chosen_at"))
        hand._remember_board_store(result.blob)
    return result


def _file_digest(folder, name: str) -> Optional[dict]:
    """``{"path", "sha256"}`` of ``folder/name`` as it is now, ``{"path", "missing"}``
    without one, ``None`` when it could not be read (the write never waits on it)."""
    path = None
    try:
        path = Path(folder) / name
        return {"path": str(path), "sha256": board_dumps.sha256_of(path.read_bytes())}
    except FileNotFoundError:
        return {"path": str(path), "missing": True}
    except Exception as exc:
        logger.debug("could not hash %s: %s", path, exc)
        return None
