# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""A hand's units, and which version of each is in force: the newest chosen wins.

What is measured on one hand comes in three units, each measured, kept and
replaced whole:

    motor    the motor calibration      calibration.yaml
    touch    the tactile zero           touch_zero.yaml
    ranges   the joint ranges           joint_ranges.yaml

Each version of a unit carries two dates: ``measured_at``, when it was
measured, and ``chosen_at``, when it was last made current on purpose
(measured, restored by an undo, kept over the board's, chosen from the board,
or written over a newer one on the board). A file keeps them as its own
measured date and ``chosen: {at, measured_at, how}``; the mark counts only
while its ``measured_at`` is the file's own, so a file rewritten by an orca_core
that does not know the mark (main 0.14 keeps keys it does not own) reads as
chosen when it was measured. A file without a mark was chosen when it was
measured; touch keys left in an old ``calibration.yaml`` are a touch zero with
no dates at all, older than any dated one.

The hand's board keeps one version of each unit (store sections 1-16) and, from
this orca_core on, their dates (section 17). A board without section 17 dates
its motor calibration by section 14 and its ranges by section 16; its touch zero
is undated. "Use the board's" is kept on this computer, in ``hand.yaml``
(:data:`BOARD_CHOICES_KEY`), for exactly the version the board held.

At connect, per unit, the version with the later ``chosen_at`` is in force,
this computer's or the board's; a version beats no version, a dated one an
undated one, and a tie goes to this computer. Nothing is copied: a version in
force from the board is applied from its store (``board.bin`` is the copy last
read). A date more than :data:`FUTURE_SLACK_S` ahead of this computer's clock is
not believed: it is logged and that version reads as undated.
"""

from __future__ import annotations

import hashlib
import json
import logging
import os
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Any, Dict, Mapping, Optional, Tuple

from . import hand_store

logger = logging.getLogger(__name__)

MOTOR = "motor"
TOUCH = "touch"
RANGES = "ranges"
UNITS = (MOTOR, TOUCH, RANGES)
LABELS = {MOTOR: "motor calibration", TOUCH: "touch zero", RANGES: "joint ranges"}

COMPUTER = "computer"
BOARD = "board"

CHOSEN = "chosen"
"""File key of a version's choice: ``{at, measured_at, how}``."""

HOW_MEASURED = "measured"
HOW_RESTORED = "restored"
HOW_KEPT = "kept over the board's"
HOW_BOARD = "chosen from the board"
HOW_CHANGED = "changed from the board's"
HOW_OVERRIDE = "written over newer ones on the board"
HOW_CLEARED = "cleared"
HOW_OLDER = "written by an older orca_core"

MIRROR_KEY = "touch_zero_mirror"
"""calibration.yaml key: which zero its touch keys mirror (an older orca_core reads them)."""

BOARD_CHOICES_KEY = "board_chosen"
"""hand.yaml key: per unit, the board's version chosen on this computer ``{at, measured_at, digest}``."""

FUTURE_SLACK_S = 24 * 3600

TOUCH_ZERO_KEYS = ("sensor_offsets", "resultant_offsets", "taxel_noise_gates")

_said: set = set()


@dataclass(frozen=True)
class Version:
    """One version of a unit: when it was measured and when it was last chosen
    (``None``: not known; such a version is older than any dated one)."""

    measured_at: Optional[str] = None
    chosen_at: Optional[str] = None
    how: Optional[str] = None

    def as_dict(self) -> Dict[str, Any]:
        return {"measured_at": self.measured_at, "chosen_at": self.chosen_at, "how": self.how}


def instant(stamp: Any) -> Optional[float]:
    """``stamp`` (ISO 8601, ``Z`` or an offset; none: UTC) as seconds, ``None`` when it is not a date."""
    if not stamp:
        return None
    try:
        when = datetime.fromisoformat(str(stamp).replace("Z", "+00:00"))
    except ValueError:
        return None
    if when.tzinfo is None:
        when = when.replace(tzinfo=timezone.utc)
    return when.timestamp()


def _plausible(version: Version, what: str) -> Version:
    """``version``, or undated when one of its dates is in the future (or not a date)."""
    now = time.time()
    for stamp in (version.measured_at, version.chosen_at):
        if stamp is None:
            continue
        at = instant(stamp)
        if at is None or at > now + FUTURE_SLACK_S:
            key = (what, str(stamp))
            if key not in _said:
                _said.add(key)
                logger.warning("%s is dated %s, %s; it is taken as undated", what, stamp,
                               "not a date" if at is None else "ahead of this computer's clock")
            return Version(None, None, version.how)
    return version


def _rank(version: Optional[Version]) -> Tuple[int, float]:
    if version is None:
        return (0, 0.0)
    at = instant(version.chosen_at)
    return (1, float("-inf")) if at is None else (1, at)


def winner(computer: Optional[Version], board: Optional[Version]) -> Optional[str]:
    """Which version is in force: :data:`BOARD` when the board's was chosen later
    than this computer's, else :data:`COMPUTER` (a tie too); ``None`` with neither."""
    if computer is None and board is None:
        return None
    return BOARD if _rank(board) > _rank(computer) else COMPUTER


def mark(measured_at: Optional[str], how: str, at: Optional[str] = None) -> Dict[str, Any]:
    """The ``chosen`` mark of a version measured at ``measured_at``, chosen now (or ``at``)."""
    return {"at": at or hand_store.now_iso(), "measured_at": measured_at, "how": how}


def file_version(doc: Optional[Mapping[str, Any]], measured_key: str, what: str) -> Version:
    """The dates of the version a file holds (``doc``), its measured date under ``measured_key``."""
    doc = doc or {}
    measured = doc.get(measured_key)
    measured = str(measured) if measured else None
    chosen = doc.get(CHOSEN)
    if isinstance(chosen, Mapping) and (str(chosen.get("measured_at")) if chosen.get("measured_at")
                                        else None) == measured and chosen.get("at"):
        version = Version(measured, str(chosen["at"]), chosen.get("how"))
    else:
        version = Version(measured, measured, None)
    return _plausible(version, what)


def digest(content: Any) -> str:
    """A short fingerprint of a unit's content, to tell one board version from another."""
    from .utils.utils import _to_plain

    text = json.dumps(_to_plain(content), sort_keys=True, default=str)   # numpy values as YAML keeps them
    return hashlib.sha1(text.encode()).hexdigest()[:16]


# --- what a board store holds ---------------------------------------------------


def board_contents(store) -> Dict[str, Any]:
    """Per unit, what the board store holds (``None`` where it holds none): the
    motor calibration (its document without the touch zero and the ratios), the
    touch zero (``{}``: a cleared one, dated in section 17), the joint ranges."""
    if store is None:
        return {unit: None for unit in UNITS}
    calibration = store.calibration or {}
    motor = {k: v for k, v in calibration.items()
             if k not in TOUCH_ZERO_KEYS and k != "joint_to_motor_ratios"}
    touch = {k: calibration[k] for k in TOUCH_ZERO_KEYS if calibration.get(k)}
    if not touch and TOUCH in (getattr(store, "units", None) or {}):
        touch = {}                      # dated in section 17 with nothing in 11-13: a cleared zero
    else:
        touch = touch or None
    ranges = store.joint_ranges if (store.joint_ranges or {}).get("joint_roms") else None
    return {MOTOR: motor if calibration.get("motor_limits") else None,
            TOUCH: touch, RANGES: ranges}


def board_versions(store, choices: Optional[Mapping[str, Any]] = None) -> Dict[str, Optional[Version]]:
    """Per unit, the dates of the board's version (``None``: it holds none). Its
    section 17 when it names the same measurement as the unit's own section,
    else section 14 / 16; then a choice of it made on this computer
    (``choices``, hand.yaml's :data:`BOARD_CHOICES_KEY`)."""
    contents = board_contents(store)
    stamps = (getattr(store, "units", None) or {}) if store is not None else {}
    own = {MOTOR: (contents[MOTOR] or {}).get("calibrated_at"),
           TOUCH: None, RANGES: (contents[RANGES] or {}).get("measured_at")}
    out: Dict[str, Optional[Version]] = {}
    for unit in UNITS:
        if contents[unit] is None:
            out[unit] = None
            continue
        measured = str(own[unit]) if own[unit] else None
        stamp = stamps.get(unit)
        if stamp and (unit == TOUCH or (stamp.get("measured_at") or None) == measured):
            version = Version(stamp.get("measured_at") or None, stamp.get("chosen_at") or None,
                              stamp.get("source") or None)
        else:
            version = Version(measured, measured, None)
        choice = (choices or {}).get(unit)
        if isinstance(choice, Mapping) and choice.get("digest") == digest(contents[unit]) \
                and (choice.get("measured_at") or None) == version.measured_at \
                and _rank(Version(None, choice.get("at"))) > _rank(version):
            version = Version(version.measured_at, str(choice["at"]), HOW_BOARD)
        out[unit] = _plausible(version, f"the {LABELS[unit]} on the hand's board")
    return out


def board_choice(store, unit: str) -> Dict[str, Any]:
    """What hand.yaml keeps when the board's version of ``unit`` is chosen now.

    Raises:
        RuntimeError: the board holds no version of ``unit``.
    """
    content = board_contents(store)[unit]
    if content is None:
        raise RuntimeError(f"the hand's board held no {LABELS[unit]} when it connected")
    version = board_versions(store)[unit]
    return {"at": hand_store.now_iso(), "measured_at": version.measured_at if version else None,
            "digest": digest(content)}


def stamps_for_board(versions: Mapping[str, Optional[Version]]) -> Dict[str, Dict[str, Any]]:
    """Section 17's records for the versions a write carries."""
    return {unit: {"measured_at": v.measured_at, "chosen_at": v.chosen_at, "source": v.how}
            for unit, v in versions.items() if v is not None}


# --- the touch zero's file ---------------------------------------------------------


def touch_zero_path(calibration_path: str) -> str:
    """Where the touch zero of the hand whose calibration is at ``calibration_path`` is kept."""
    folder, name = os.path.split(calibration_path)
    if name == hand_store.CALIBRATION_FILE:
        return os.path.join(folder, hand_store.TOUCH_ZERO_FILE)
    stem, ext = os.path.splitext(name)
    return os.path.join(folder, f"{stem}.touch_zero{ext or '.yaml'}")


def _zero_of(doc: Mapping[str, Any]) -> Dict[str, Any]:
    return {k: doc[k] for k in TOUCH_ZERO_KEYS if k in doc}


_NOW = object()


def later_than(rival: Optional[str]) -> str:
    """Now, or a second after ``rival`` (a version this one must beat) when that is not earlier."""
    now = hand_store.now_iso()
    at = instant(rival)
    if at is not None and (instant(now) or 0.0) <= at:
        return datetime.fromtimestamp(at + 1, timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")
    return now


def previous_touch_zero_path(calibration_path: str) -> str:
    """Where the touch zero a newer one replaced, or that lost to it, is kept."""
    stem, ext = os.path.splitext(touch_zero_path(calibration_path))
    return f"{stem}.previous{ext or '.yaml'}"


def _mtime_iso(path: str) -> Optional[str]:
    try:
        return datetime.fromtimestamp(os.path.getmtime(path), timezone.utc).isoformat(
            timespec="seconds").replace("+00:00", "Z")
    except OSError:
        return None


def _resolve_touch(calibration_path: str) -> Dict[str, Any]:
    """This computer's touch zero versions: ``touch_zero.yaml`` (``file``) and the
    touch keys ``calibration.yaml`` holds (``legacy``), each ``(zero, version)`` or
    None, and which of them is this computer's (``mine``: "file" | "legacy" | None).

    The keys are the mirror of the zero in force (:data:`MIRROR_KEY` names it)
    while they hold it; keys that differ from both were written by an older
    orca_core after the zero moved out: dated by when calibration.yaml was
    written, they win or lose under the usual rule. Without ``touch_zero.yaml``,
    keys of an old file are an undated zero."""
    path = touch_zero_path(calibration_path)
    file = None
    if os.path.exists(path):
        doc = hand_store.read_doc(path, "touch_zero")
        if doc:
            file = (_zero_of(doc), file_version(doc, "measured_at", f"the touch zero in {path}"))
    legacy = None
    if os.path.exists(calibration_path):
        doc = hand_store.read_doc(calibration_path, "calibration")
        keys = _zero_of(doc)
        if MIRROR_KEY in doc:
            # This version mirrored a zero here: keys that no longer match were written since by an
            # older orca_core (a zero, or a Reset Zero), even when they equal touch_zero.yaml's.
            if doc[MIRROR_KEY] != digest(keys):
                at = _mtime_iso(calibration_path)
                legacy = (keys, _plausible(Version(at, at, HOW_OLDER), f"the touch zero in {calibration_path}"))
        elif file is None:
            if any(keys.values()):
                legacy = (keys, Version(None, None, None))      # a file from before touch_zero.yaml
        elif keys and keys != file[0]:
            at = _mtime_iso(calibration_path)
            legacy = (keys, _plausible(Version(at, at, HOW_OLDER), f"the touch zero in {calibration_path}"))
    mine = None
    if file is not None:
        mine = "legacy" if legacy is not None and _rank(legacy[1]) > _rank(file[1]) else "file"
    elif legacy is not None:
        mine = "legacy"
    return {"file": file, "legacy": legacy, "mine": mine}


def read_touch_zero(calibration_path: Optional[str]) -> Tuple[Dict[str, Any], Optional[Version], Optional[str]]:
    """This computer's touch zero of the hand: ``(zero, version, file)``.

    ``touch_zero.yaml`` (a cleared zero is a version too, holding nothing), or
    the touch keys of ``calibration.yaml`` when they are not the mirror of the
    zero in force (:func:`_resolve_touch`), else ``({}, None, None)``."""
    if not calibration_path:
        return {}, None, None
    found = _resolve_touch(calibration_path)
    if found["mine"] is None:
        return {}, None, None
    zero, version = found[found["mine"]]
    return dict(zero), version, (touch_zero_path(calibration_path) if found["mine"] == "file"
                                 else calibration_path)


def _touch_doc(zero: Optional[Mapping[str, Any]], version: Version) -> Dict[str, Any]:
    doc: Dict[str, Any] = {"measured_at": version.measured_at}
    if version.chosen_at:
        doc[CHOSEN] = mark(version.measured_at, version.how or HOW_MEASURED, version.chosen_at)
    doc.update({k: zero[k] for k in TOUCH_ZERO_KEYS if k in (zero or {})})
    return doc


def older_zero_pending(calibration_path: Optional[str]) -> bool:
    """Whether calibration.yaml holds a zero an older orca_core wrote that is dated
    by the file (:func:`_resolve_touch`) and not yet a version of its own."""
    if not calibration_path or _newer_schema(calibration_path):
        return False
    legacy = _resolve_touch(calibration_path)["legacy"]
    return legacy is not None and legacy[1].how == HOW_OLDER


def _newer_schema(calibration_path: str) -> bool:
    """Whether a newer orca_core wrote calibration.yaml or touch_zero.yaml: neither is settled here."""
    for path in (calibration_path, touch_zero_path(calibration_path)):
        if os.path.exists(path) and hand_store.schema_of(hand_store.read_doc(path, "touch")) > hand_store.SCHEMA:
            return True
    return False


def _accounted_for(calibration_path: str) -> None:
    """calibration.yaml's touch keys are a version of their own now: its mirror key
    says so (the keys themselves become the mirror of the zero in force on the next
    write), so they are never taken for a new version again."""
    doc = hand_store.read_doc(calibration_path, "calibration")
    if hand_store.schema_of(doc) > hand_store.SCHEMA:
        return
    hand_store.write_doc(calibration_path, {**doc, MIRROR_KEY: digest(_zero_of(doc))})


def keep_zero_of(calibration_path: str) -> None:
    """The touch keys of ``calibration_path`` as this computer's undated zero, when it holds
    none yet (the file is about to be swapped away)."""
    path = touch_zero_path(calibration_path)
    keys = _zero_of(hand_store.read_doc(calibration_path, "calibration"))
    if any(keys.values()) and not os.path.exists(path):
        hand_store.write_doc(path, _touch_doc(keys, Version(None, None, None)))


def settle_touch(calibration_path: str) -> None:
    """Touch keys of ``calibration.yaml`` that are no mirror become a version of
    their own in ``touch_zero.yaml``: the one there without it; with it, the
    one chosen later stays there and the other is kept as
    ``touch_zero.previous.yaml``. Nothing is dropped, and settling the same keys
    again changes nothing (a zero equal to the file's only redates it when it
    wins). Nothing is settled in files a newer orca_core wrote."""
    if _newer_schema(calibration_path):
        return
    found = _resolve_touch(calibration_path)
    if found["legacy"] is None:
        return
    path = touch_zero_path(calibration_path)
    if found["file"] is not None and found["file"][0] == found["legacy"][0]:
        # The same zero (settled before, or a Reset Zero equal to a cleared one here): no previous
        # to keep, only the date when the keys' is later.
        if found["mine"] == "legacy":
            hand_store.write_doc(path, _touch_doc(*found["legacy"]))
        _accounted_for(calibration_path)
        return
    if found["file"] is None:
        hand_store.write_doc(path, _touch_doc(*found["legacy"]))
        _accounted_for(calibration_path)
        logger.info("the touch zero kept in %s moved to %s", calibration_path, path)
        return
    loser = "file" if found["mine"] == "legacy" else "legacy"
    hand_store.write_doc(previous_touch_zero_path(calibration_path), _touch_doc(*found[loser]))
    if found["mine"] == "legacy":
        hand_store.write_doc(path, _touch_doc(*found["legacy"]))
    _accounted_for(calibration_path)
    logger.info("an older orca_core wrote a touch zero into %s: it %s the one in %s (the other is kept "
                "as %s)", calibration_path, "replaces" if found["mine"] == "legacy" else "loses to",
                path, os.path.basename(previous_touch_zero_path(calibration_path)))


def with_mirror(doc: Mapping[str, Any], zero: Mapping[str, Any]) -> Dict[str, Any]:
    """``doc`` (a calibration document) holding ``zero`` in its touch keys, for an
    orca_core that reads the zero there (main 0.14), and :data:`MIRROR_KEY`."""
    out = {k: v for k, v in doc.items() if k not in TOUCH_ZERO_KEYS and k != MIRROR_KEY}
    out.update({k: zero[k] for k in TOUCH_ZERO_KEYS if k in zero})
    out[MIRROR_KEY] = digest(_zero_of(zero))
    return out


def mirror_touch(calibration_path: str, zero: Mapping[str, Any]) -> None:
    """Make ``calibration.yaml``'s touch keys the mirror of ``zero`` (the zero in
    force), unless there is no such file or a newer orca_core wrote it."""
    if not os.path.exists(calibration_path):
        return
    settle_touch(calibration_path)          # a zero an older orca_core wrote there is kept first
    doc = hand_store.read_doc(calibration_path, "calibration")
    if hand_store.schema_of(doc) > hand_store.SCHEMA:
        return
    mirrored = with_mirror(doc, zero)
    if mirrored != doc:
        hand_store.write_doc(calibration_path, mirrored)


def write_touch_zero(calibration_path: str, zero: Optional[Mapping[str, Any]], *,
                     how: str = HOW_MEASURED, measured_at: Any = _NOW,
                     chosen_at: Optional[str] = None, beat: Optional[str] = None,
                     keep_previous: bool = True) -> str:
    """Make ``zero`` the hand's touch zero on this computer (``None``: cleared),
    measured at ``measured_at`` (default now, ``None``: undated; a cleared one
    has none) and chosen now (``chosen_at``; after ``beat``, the board's chosen
    date it must win over), in ``touch_zero.yaml``. The zero it replaces is kept
    as ``touch_zero.previous.yaml`` (``keep_previous``), and calibration.yaml's
    touch keys become its mirror. Returns the file written."""
    settle_touch(calibration_path)
    path = touch_zero_path(calibration_path)
    if measured_at is _NOW:
        measured_at = hand_store.now_iso() if zero else None
    if keep_previous and os.path.exists(path):
        hand_store.write_doc(previous_touch_zero_path(calibration_path), hand_store.read_doc(path, "touch_zero"))
    version = Version(measured_at, chosen_at or later_than(beat), how)
    hand_store.write_doc(path, _touch_doc(zero, version))
    mirror_touch(calibration_path, dict(zero or {}))
    return path


def choose_touch_zero(calibration_path: str, how: str, beat: Optional[str] = None) -> str:
    """This computer's touch zero, as it is (an undated one stays undated), chosen
    now (``how``; after ``beat``).

    Raises:
        RuntimeError: this computer holds none.
    """
    zero, version, _ = read_touch_zero(calibration_path)
    if version is None:
        raise RuntimeError("this computer holds no touch zero for the hand")
    return write_touch_zero(calibration_path, zero or None, how=how, measured_at=version.measured_at,
                            beat=beat, keep_previous=False)


# --- joint_ranges.yaml ---------------------------------------------------------------


def choose_joint_ranges(folder: str, how: str, at: Optional[str] = None) -> None:
    """The hand's ``joint_ranges.yaml``, as it is, chosen now (or ``at``).

    Raises:
        RuntimeError: there is none.
    """
    path = os.path.join(folder, hand_store.JOINT_RANGES_FILE)
    doc = hand_store.read_doc(path, "joint_ranges") if os.path.exists(path) else {}
    if not doc.get("joint_roms"):
        raise RuntimeError("this computer holds no joint ranges for the hand")
    measured = file_version(doc, "measured_at", path).measured_at or doc.get("measured_at")
    hand_store.write_doc(path, {**doc, CHOSEN: mark(str(measured) if measured else None, how, at)})


def describe(computer: Optional[Version], board: Optional[Version], in_force: Optional[str]) -> Dict[str, Any]:
    """One unit as the console shows it."""
    return {"in_force": in_force,
            "computer": computer.as_dict() if computer is not None else None,
            "board": board.as_dict() if board is not None else None}


def stored_in_force(folder, joint_ids) -> Dict[str, Dict[str, Any]]:
    """What the hand filed in ``folder`` has in force by its files and the copy
    of its board's store last read (``board.bin``), as it would at connect:
    per unit ``{"in_force": "computer" | "board" | None, "doc": ...}`` -- the
    motor calibration document, the joint ranges (as ``read_joint_ranges``
    gives them, for ``joint_ids``), the touch zero. For readers without a hand
    object (the rig's archive of a hand); never talks to the board."""
    from pathlib import Path

    from . import board_store, calibration_store

    folder = Path(folder)
    calibration_path = str(folder / hand_store.CALIBRATION_FILE)
    try:
        store = board_store.unpack((folder / hand_store.BOARD_STORE_FILE).read_bytes())
    except (OSError, board_store.BoardStoreError):
        store = None
    choices = hand_store.read_hand(folder).get(BOARD_CHOICES_KEY)
    board = board_versions(store, choices if isinstance(choices, dict) else {})
    contents = board_contents(store)

    doc = {k: v for k, v in calibration_store.read_document(calibration_path).items()
           if k not in TOUCH_ZERO_KEYS}
    computer = calibration_store.version_of(doc) if doc.get("motor_limits") else None
    motor = winner(computer, board[MOTOR])

    file_ranges = hand_store.read_joint_ranges(folder, joint_ids)
    board_ranges = hand_store.applicable_joint_ranges(
        contents[RANGES], joint_ids, "the board store last read",
        unknown_joints_level=logging.DEBUG) if contents[RANGES] else {}
    ranges = winner(file_version(file_ranges, "measured_at", "joint ranges") if file_ranges else None,
                    board[RANGES] if board_ranges else None)

    zero, mine, _ = read_touch_zero(calibration_path)
    touch = winner(mine, board[TOUCH])
    return {MOTOR: {"in_force": motor, "doc": contents[MOTOR] if motor == BOARD else (doc if computer else {})},
            RANGES: {"in_force": ranges, "doc": board_ranges if ranges == BOARD else file_ranges},
            TOUCH: {"in_force": touch, "doc": (contents[TOUCH] or {}) if touch == BOARD else zero}}
