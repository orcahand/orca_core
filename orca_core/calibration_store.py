# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""``calibration.yaml``: what a motor calibration measured, and which one it was.

The file holds measurements only: motor limits, measured travel and drive
currents, encoder anchors and measured spans, plus whatever other routines keep
there. The tactile zero is a unit of its own (``touch_zero.yaml``,
:mod:`orca_core.hand_units`): touch keys an older orca_core kept here are moved
out the next time the file is written. The joint-to-motor ratio is derived when the file is
loaded, from the limits and the joint ranges in force then, so a calibration
taken under other ranges still maps correctly. Each joint's ``fingerprint``
says which motor and directions its limits were taken against.

``sequence`` counts calibrations of this hand on this computer and
``calibrated_at`` says when the last one ran (its ``measured_at``); ``chosen``
when it was last made current on purpose (:func:`orca_core.hand_units.mark`).
A new calibration first moves the file it replaces to
``calibration.previous.yaml``, the one step of undo.
"""

from __future__ import annotations

import logging
import os
from typing import Any, Dict, Mapping, Optional

from . import hand_units
from .calibration import FINGERPRINT, CalibrationResult, joint_encoder_calibration_to_yaml
from .constants import (
    CALIBRATED,
    DRIVE_CURRENT_MEASURED,
    JOINT_ENCODER_CALIBRATION,
    JOINT_ROMS_MEASURED,
    JOINT_TO_MOTOR_RATIOS,
    MOTOR_LIMITS_DICT,
    MOTOR_TRAVEL_MEASURED,
    WRIST_CALIBRATED,
)
from .hand_store import (
    CALIBRATION_FILE,
    PREVIOUS_CALIBRATION_FILE,
    SCHEMA,
    SCHEMA_KEY,
    _refuse_packaged,
    now_iso,
    read_doc,
    schema_of,
    write_doc,
)
from .utils.utils import write_text_atomic

logger = logging.getLogger(__name__)

SEQUENCE = "sequence"
CALIBRATED_AT = "calibrated_at"
SOURCE = "source"
# Set while a calibration run is still writing; left set by a run that stopped.
IN_PROGRESS = "in_progress"
KIND = "calibration"
ROM_FRAME = "rom_frame"
# What one calibration is: replaced whole when another calibration is adopted.
CALIBRATION_KEYS = frozenset({
    MOTOR_LIMITS_DICT, WRIST_CALIBRATED, CALIBRATED, MOTOR_TRAVEL_MEASURED,
    DRIVE_CURRENT_MEASURED, JOINT_ENCODER_CALIBRATION, JOINT_ROMS_MEASURED,
    JOINT_TO_MOTOR_RATIOS, FINGERPRINT, SEQUENCE, CALIBRATED_AT, SOURCE, IN_PROGRESS,
    ROM_FRAME, hand_units.CHOSEN,
})
# The tactile zero, a unit of its own (touch_zero.yaml); an older file kept it here.
TACTILE_ZERO_KEYS = hand_units.TOUCH_ZERO_KEYS


def _not_calibration(doc: Mapping[str, Any]) -> Dict[str, Any]:
    """What other routines keep in the file: this computer's, so restoring or
    adopting a calibration never changes it. Not the touch zero (its own unit)."""
    return {k: v for k, v in doc.items()
            if k not in CALIBRATION_KEYS and k != SCHEMA_KEY and k not in TACTILE_ZERO_KEYS
            and k != hand_units.MIRROR_KEY}


def _kept_here(path: str) -> Dict[str, Any]:
    """:func:`_not_calibration` of the file at ``path``; nothing from a newer orca_core's."""
    if not os.path.exists(path):
        return {}
    doc = _read(path)
    if schema_of(doc) > SCHEMA:
        return {}
    return _not_calibration(doc)


def version_of(doc: Mapping[str, Any], where: str = "this computer's calibration") -> "hand_units.Version":
    """The dates of the calibration ``doc``: measured at ``calibrated_at``, chosen at its mark."""
    return hand_units.file_version(doc, CALIBRATED_AT, where)


def _measured(doc: Mapping[str, Any]) -> Optional[str]:
    return str(doc[CALIBRATED_AT]) if doc.get(CALIBRATED_AT) else None


def write(path: str, doc: Mapping[str, Any]) -> None:
    """Write a calibration document. Touch keys an older orca_core left in the
    file become a version of their own first (hand_units.settle_touch); the
    file's touch keys then mirror this computer's touch zero, for an orca_core
    that reads it there (main 0.14), or are left out with none."""
    hand_units.settle_touch(path)
    zero, version, _ = hand_units.read_touch_zero(path)
    doc = {k: v for k, v in doc.items() if k not in TACTILE_ZERO_KEYS and k != hand_units.MIRROR_KEY}
    write_doc(path, hand_units.with_mirror(doc, zero) if version is not None else doc)


_write = write


def previous_path(path: str) -> str:
    """Where the calibration before the one at ``path`` is kept."""
    folder, name = os.path.split(path)
    if name == CALIBRATION_FILE:
        return os.path.join(folder, PREVIOUS_CALIBRATION_FILE)
    stem, ext = os.path.splitext(name)
    return os.path.join(folder, f"{stem}.previous{ext or '.yaml'}")


def swap_path(path: str) -> str:
    """Where the current calibration waits while :func:`restore_previous` swaps."""
    stem, ext = os.path.splitext(path)
    return f"{stem}.swap{ext or '.yaml'}"


def recover_swap(path: str) -> None:
    """Finish or undo a :func:`restore_previous` that was interrupted, so the
    pair of files is always one of its two whole states."""
    swap = swap_path(path)
    if not os.path.exists(swap):
        return
    if not os.path.exists(path):
        os.replace(swap, path)                      # stopped after step 1: undo it
    elif not os.path.exists(previous_path(path)):
        os.replace(swap, previous_path(path))       # stopped after step 2: finish it


class NewerCalibrationError(RuntimeError):
    """The calibration file was written by a newer orca_core; only a new
    calibration replaces it."""


def _read(path: str) -> Dict[str, Any]:
    try:
        recover_swap(path)
    except OSError:
        pass
    return read_doc(path, KIND)


def read_document(path: Optional[str]) -> Dict[str, Any]:
    """The calibration document at ``path``; ``{}`` when there is none, or when
    a newer orca_core wrote it: what it holds is never used to drive motors."""
    if not path:
        return {}
    doc = _read(path)
    if schema_of(doc) > SCHEMA:
        logger.warning(
            "%s was written by a newer orca_core, so this one does not use it: the hand "
            "reads as uncalibrated until it is calibrated again, which keeps that file as "
            "%s", path, os.path.basename(previous_path(path)))
        return {}
    return doc


def check_writable(path: str) -> None:
    """Refuse to change a calibration file a newer orca_core wrote, other than
    by replacing it with a new calibration.

    Raises:
        NewerCalibrationError: it was written by a newer orca_core.
    """
    if os.path.exists(path) and schema_of(_read(path)) > SCHEMA:
        raise NewerCalibrationError(
            f"{path} was written by a newer orca_core and is left as it is; calibrate "
            "the hand to replace it (it is then kept as the previous calibration)")


def previous_stamp(path: str) -> Optional[Dict[str, Any]]:
    """:func:`stamp_of` the calibration kept before the one at ``path``, ``None``
    when none is kept."""
    previous = previous_path(path)
    return stamp_of(_read(previous)) if os.path.exists(previous) else None


def stamp_of(doc: Mapping[str, Any]) -> Dict[str, Any]:
    """``{"sequence", "calibrated_at"}`` of a calibration document."""
    try:
        sequence = int(doc.get(SEQUENCE) or 0)
    except (TypeError, ValueError, OverflowError):
        sequence = 0
    calibrated_at = doc.get(CALIBRATED_AT)
    return {"sequence": sequence, "calibrated_at": str(calibrated_at) if calibrated_at else None}


def measurements(result: CalibrationResult, *, include_encoder: bool) -> Dict[str, Any]:
    """The parts of ``result`` a calibration document stores."""
    doc: Dict[str, Any] = {
        MOTOR_LIMITS_DICT: {
            motor_id: list(limits) for motor_id, limits in result.motor_limits_dict.items()
        },
        WRIST_CALIBRATED: result.wrist_calibrated,
        CALIBRATED: result.calibrated,
        MOTOR_TRAVEL_MEASURED: {
            joint: round(float(travel), 2)
            for joint, travel in result.motor_travel_measured_dict.items()
            if travel is not None
        },
        DRIVE_CURRENT_MEASURED: {
            joint: {direction: round(float(current), 1)
                    for direction, current in sorted(per_direction.items())}
            for joint, per_direction in sorted(result.drive_current_measured_dict.items())
        },
    }
    if include_encoder:
        doc[JOINT_ENCODER_CALIBRATION] = joint_encoder_calibration_to_yaml(
            result.joint_encoder_calibration_dict
        )
        doc[JOINT_ROMS_MEASURED] = {
            joint: list(rom) for joint, rom in result.joint_roms_measured_dict.items()
        }
    return doc


def save(
    path: str,
    result: CalibrationResult,
    *,
    include_encoder: bool,
    fingerprint: Optional[Mapping[str, str]] = None,
    start_run: bool = False,
    stamp: bool = False,
    in_progress: Optional[bool] = None,
    beat: Optional[str] = None,
) -> Dict[str, Any]:
    """Write ``result``'s measurements to ``path`` in one atomic replace.

    Keys this module does not own are kept. ``start_run`` marks the first
    write of a new calibration: the file it replaces becomes
    ``calibration.previous.yaml`` and ``sequence`` goes up by one, except a run
    that stopped before it finished, which is replaced and not kept. ``stamp``
    (implied by ``start_run``) sets ``calibrated_at`` to now, and chooses it
    then (or a second after ``beat``, the chosen date of a board calibration it
    must win over, when that is not earlier).
    ``in_progress`` sets or clears the mark of a run still writing (``None``
    leaves it). Returns the document written.

    Raises:
        NewerCalibrationError: a newer orca_core wrote ``path`` and this is
            not the start of a new calibration.
    """
    _refuse_packaged(path)
    if not start_run:
        check_writable(path)
    doc = read_document(path)
    if start_run:
        _keep_as_previous(path, doc)
        doc[SEQUENCE] = stamp_of(doc)["sequence"] + 1
        doc.pop(SOURCE, None)
    if start_run or stamp:
        doc[CALIBRATED_AT] = now_iso()
        doc[hand_units.CHOSEN] = hand_units.mark(doc[CALIBRATED_AT], hand_units.HOW_MEASURED,
                                                 max(doc[CALIBRATED_AT], hand_units.later_than(beat)))
    doc.pop(JOINT_TO_MOTOR_RATIOS, None)
    doc.update(measurements(result, include_encoder=include_encoder))
    if fingerprint is not None:
        doc[FINGERPRINT] = dict(sorted(fingerprint.items()))
    if in_progress:
        doc[IN_PROGRESS] = True
    elif in_progress is not None:
        doc.pop(IN_PROGRESS, None)
    _write(path, doc)
    return {k: v for k, v in doc.items() if k not in TACTILE_ZERO_KEYS and k != hand_units.MIRROR_KEY}


def _keep_as_previous(path: str, current: Mapping[str, Any]) -> None:
    """Copy the calibration at ``path`` (read as ``current``) to the previous
    one, unless it is a run that stopped before it finished: the last
    complete calibration stays the previous one then."""
    if os.path.exists(path) and not current.get(IN_PROGRESS):
        with open(path, encoding="utf-8") as file:
            write_text_atomic(previous_path(path), file.read())


def adopt(
    path: str, document: Mapping[str, Any], *, source: str,
    how: str = hand_units.HOW_BOARD, keep_sequence: bool = False, chosen_at: Optional[str] = None,
) -> Dict[str, Any]:
    """Make ``document`` (a whole calibration from elsewhere, e.g. a hand's board)
    the calibration at ``path``, keeping the one it replaces as previous.

    Its ``calibrated_at`` is kept, it is chosen now (``how``; or at ``chosen_at``), and its ratios
    and touch zero (a unit of its own) are dropped. Keys of the file here that
    a calibration does not own are kept. ``sequence`` counts on from the higher
    of the two, or is kept as it is with ``keep_sequence``.
    """
    _refuse_packaged(path)
    current = read_document(path)
    doc = {k: v for k, v in document.items()
           if k not in (JOINT_TO_MOTOR_RATIOS, SCHEMA_KEY, hand_units.MIRROR_KEY, *TACTILE_ZERO_KEYS)}
    doc.update(_kept_here(path))
    _keep_as_previous(path, current)
    theirs = stamp_of(document)["sequence"]
    doc[SEQUENCE] = theirs if keep_sequence else max(stamp_of(current)["sequence"], theirs) + 1
    doc[SOURCE] = source
    doc[hand_units.CHOSEN] = hand_units.mark(_measured(document), how, chosen_at)
    _write(path, doc)
    return doc


def choose(path: str, how: str = hand_units.HOW_KEPT, beat: Optional[str] = None) -> Dict[str, Any]:
    """The calibration at ``path``, as it is, chosen now (``how``; a second after
    ``beat``, the chosen date it must win over, when that is not earlier). Returns it.

    Raises:
        FileNotFoundError: there is no calibration at ``path``.
        NewerCalibrationError: a newer orca_core wrote it.
    """
    check_writable(path)
    doc = read_document(path)
    if not doc.get(MOTOR_LIMITS_DICT):
        raise FileNotFoundError(f"no calibration kept in {path}")
    doc[hand_units.CHOSEN] = hand_units.mark(_measured(doc), how, hand_units.later_than(beat))
    _write(path, doc)
    return doc


def restore_previous(path: str) -> Dict[str, Any]:
    """Swap the calibration at ``path`` with its previous one, so restoring
    twice gets back where it started; the one brought back is chosen now.
    Keys a calibration does not own stay as they were in force, and a touch
    zero an older file kept here stays the one in force (moved to
    touch_zero.yaml). Returns the stamp now in force.

    Raises:
        FileNotFoundError: there is no previous calibration to restore.
    """
    recover_swap(path)
    previous = previous_path(path)
    if not os.path.exists(previous):
        raise FileNotFoundError(f"no previous calibration kept beside {path}")
    kept = _kept_here(path)
    if os.path.exists(path):
        # A zero kept in the file being swapped away stays the one in force: settled, or, from a
        # newer orca_core's file (never settled), taken once when this computer holds none.
        if hand_units._newer_schema(path):
            hand_units.keep_zero_of(path)
        else:
            hand_units.settle_touch(path)
    # Three renames, each atomic: every state in between is whole, and
    # recover_swap puts an interrupted one right on the next read.
    if os.path.exists(path):
        os.replace(path, swap_path(path))
    os.replace(previous, path)
    if os.path.exists(swap_path(path)):
        os.replace(swap_path(path), previous)
    restored = read_document(path)
    if restored:
        # The keys in force before the swap stay in force, in one atomic replace.
        doc = {**{k: v for k, v in restored.items() if k in CALIBRATION_KEYS}, **kept}
        doc[hand_units.CHOSEN] = hand_units.mark(_measured(restored), hand_units.HOW_RESTORED)
        write_doc(path, doc)                # the restored file's own touch keys are no zero of now
        write(path, doc)
    return stamp_of(read_document(path))
