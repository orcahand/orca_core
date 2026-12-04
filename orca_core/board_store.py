# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""The hand's identity and calibration as its own board stores them.

A hand's calibration is a document whose shape follows the hand: how many
joints it drives, and which of the optional sections it has. So this encoding
carries its own structure — a joint-name table, length-tagged sections, an
explicit payload length — and nothing that reads it assumes a size or a joint
ordering. An older reader skips a section type it does not know.

Layout, little-endian throughout (the board is):

    header, 16 bytes
      0   4  magic b"OHC1"
      4   1  layout version
      5   1  section count
      6   2  flags: bit0 calibrated, bit1 wrist_calibrated
      8   4  sequence number, higher wins between the board's two slots
      12  2  payload length
      14  2  CRC-16/XMODEM over header[:14] + payload
    payload, one length-tagged section each
      0   1  section type
      1   1  record count
      2   2  body length
      4   .. body

Section 14 carries the calibration's stamp (its ``sequence`` and
``calibrated_at`` on the computer that made it) and section 15 each joint's
fingerprint, so a copy read off a board is as checkable as the file it came
from. The joint-to-motor ratios are still packed for readers that need them,
but nothing here trusts them: a hand derives its own.

Section 16 carries joint ranges measured on the hand (absolute end-stop
angles in degrees, what a ``joint_ranges.yaml`` holds), apart from the
calibration document; its record count is the number of joints:

    section 16 body
      0   1  measured_at length m, then m ASCII bytes
      ..  1  source length s, then s ASCII bytes (cut to 255)
      ..     per joint: u8 index into the joint names, f64 lo, f64 hi

Section 17 dates each unit the store carries (:mod:`orca_core.hand_units`):
when it was measured, when it was last chosen, and how; a store without it
dates the motor calibration by section 14 and the ranges by section 16, and
leaves the touch zero undated. Its record count is the number of units:

    section 17 body, per unit
      0   1  unit: 1 motor calibration, 2 touch zero, 3 joint ranges
      ..     measured_at, chosen_at, source: each u8 length, then ASCII bytes

Section 18 carries the joint map measured with the ranges of section 16
(:mod:`orca_core.joint_map`: each joint's angle from every motor's share of
its travel, with the joints' coupling), and is only read with section 16. A
reader without it uses section 16's straight lines. Its record count is the
number of joints with a row:

    section 18 body
      0   1  map format (1)
      1   1  map kind: 1 coupled hinge
      2   1  shape length n, then n ASCII bytes (the shared shape it was fitted with)
      ..     per joint: u8 index into the joint names, f64 knot (rest share),
             f64 offset (degrees), u8 count of linear terms, each u8 partner
             index and f64 degrees per share, u8 count of hinge terms, the same

A 17-joint coupled hinge map with 125 terms takes about 1.6 kB of the 16 kB slot.

Any other section type (19 and up) belongs to a newer writer. This reader
skips it, but keeps its bytes (``BoardStore.unknown_sections``), and a push
packs them back unchanged (``pack(carry=...)``), so writing the board never
erases data this version does not understand. The layout version stays 1:
new data comes as new section types, never as a new layout.

Rules for such a type, since a push rebuilds everything around it:
- it must stand on its own: it may not refer to joints or fingertips by their
  index in sections 2 or 10, because a push rebuilds those tables from its
  own data (sorted by name), so an index could come to mean another joint;
  name them in the section itself;
- its position is not significant: carried sections go after the ones a push
  builds;
- header flag bits other than 0 and 1 are not carried, so it may not use them.

Values are float64, not because the hardware needs it — a 14-bit encoder step
is ~4e-4 rad, some six orders coarser — but because space is not scarce here
and an exact round-trip means the file mirrored from the board equals what
calibration produced, with no digits lost in between.
"""

from __future__ import annotations

import logging
import struct
from dataclasses import dataclass
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

logger = logging.getLogger(__name__)

MAGIC = b"OHC1"
LAYOUT_VERSION = 1

_HEADER_FMT = "<4sBBHIHH"
HEADER_BYTES = struct.calcsize(_HEADER_FMT)
_SECTION_FMT = "<BBH"
_SECTION_BYTES = struct.calcsize(_SECTION_FMT)

# One store slot of the board's flash map (__cal_store_slot_size in orca_firmware's
# OpenRB-150 linker script, the authority). A packed store must fit one slot.
SLOT_BYTES = 0x4000


FLAG_CALIBRATED = 1 << 0
FLAG_WRIST_CALIBRATED = 1 << 1

# Section types. Numbers are permanent: a reader skips what it does not know,
# so a retired type is never reused.
SEC_IDENTITY = 1
SEC_JOINT_NAMES = 2
SEC_RATIOS = 3
SEC_MOTOR_LIMITS = 4
SEC_TRAVEL = 5
SEC_ENCODER_ANCHORS = 6
SEC_ROMS_MEASURED = 7
SEC_DRIVE_CURRENTS = 8
SEC_ROM_FRAME = 9
# Tactile calibration a touch hand keeps in the same document, as float32: the
# sensor reports each axis on a single-byte scale, far coarser than float32.
SEC_FINGER_NAMES = 10
SEC_TAXEL_GATES = 11
SEC_SENSOR_OFFSETS = 12
SEC_RESULTANT_OFFSETS = 13
SEC_STAMP = 14
SEC_FINGERPRINT = 15
SEC_JOINT_RANGES = 16
SEC_UNIT_STAMPS = 17
SEC_JOINT_MAP = 18

# Section 17's unit codes, permanent like the section types.
_UNIT_CODES = {"motor": 1, "touch": 2, "ranges": 3}
_UNIT_NAMES = {code: name for name, code in _UNIT_CODES.items()}

# Every section type this version owns: it builds each of them from what it
# is given, and a push replaces them. Any other type is carried, never built.
KNOWN_SECTIONS = frozenset({
    SEC_IDENTITY, SEC_JOINT_NAMES, SEC_RATIOS, SEC_MOTOR_LIMITS, SEC_TRAVEL,
    SEC_ENCODER_ANCHORS, SEC_ROMS_MEASURED, SEC_DRIVE_CURRENTS, SEC_ROM_FRAME,
    SEC_FINGER_NAMES, SEC_TAXEL_GATES, SEC_SENSOR_OFFSETS, SEC_RESULTANT_OFFSETS,
    SEC_STAMP, SEC_FINGERPRINT, SEC_JOINT_RANGES, SEC_UNIT_STAMPS, SEC_JOINT_MAP,
})

_ROM_FRAMES = {1: "anchor", 2: "centered"}

# Section 18's map kinds, permanent like the section types.
_MAP_KINDS = {1: "coupled-hinge"}
_MAP_KIND_CODES = {name: code for code, name in _MAP_KINDS.items()}
_ROM_FRAME_CODES = {name: code for code, name in _ROM_FRAMES.items()}

_UNSET_U8 = 0xFF


class BoardStoreError(ValueError):
    """A blob that cannot be trusted: wrong magic, bad CRC, truncated."""


class StoreFullError(BoardStoreError):
    """What was to be packed does not fit one slot."""


@dataclass(frozen=True)
class RawSection:
    """A section of a type this version does not own, exactly as it was stored."""

    type_code: int
    count: int
    body: bytes


def crc16(data: bytes, crc: int = 0) -> int:
    """CRC-16/XMODEM (poly 0x1021, init 0).

    The same one the SAM-BA bootloader's ``Z`` command returns, so a slot
    written through the bootloader can be verified without running firmware.
    """
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


@dataclass(frozen=True)
class BoardIdentity:
    """What provisioning assigns to a hand. ``None`` where unprovisioned."""

    side: Optional[str] = None          # "left" | "right"
    hw_version: Optional[int] = None
    config: Optional[int] = None        # sensing config code
    serial: Optional[str] = None

    @property
    def provisioned(self) -> bool:
        return self.side is not None


@dataclass(frozen=True)
class BoardStore:
    """What a slot held: the calibration document, plus who the hand is, plus
    joint ranges measured on it (``{"measured_at", "source", "joint_roms"}``,
    the shape of a ``joint_ranges.yaml``, with its ``joint_map`` when section 18
    holds one; ``None`` when the board holds none),
    plus the dates of each unit (section 17: ``{unit: {"measured_at",
    "chosen_at", "source"}}``; ``None`` for a store written without them)."""

    calibration: Dict[str, Any]
    identity: BoardIdentity
    sequence: int
    joint_ranges: Optional[Dict[str, Any]] = None
    units: Optional[Dict[str, Dict[str, Any]]] = None
    # The sections of types this version does not own, in the order stored.
    unknown_sections: Tuple[RawSection, ...] = ()


def _finger_order(calibration: Mapping[str, Any]) -> List[str]:
    """Every fingertip the tactile sections mention, deterministically."""
    seen: Dict[str, None] = {}
    for key in ("taxel_noise_gates", "sensor_offsets", "resultant_offsets"):
        for finger in (calibration.get(key) or {}):
            seen.setdefault(str(finger), None)
    return sorted(seen)


def _name_table(type_code: int, names: Sequence[str]) -> bytes:
    body = b"".join(
        struct.pack("<B", len(n.encode("ascii"))) + n.encode("ascii") for n in names
    )
    return _section(type_code, len(names), body)


def _joint_order(calibration: Mapping[str, Any],
                 joint_ranges: Optional[Mapping[str, Any]] = None) -> List[str]:
    """Every joint the document and the ranges mention, in a deterministic order."""
    seen: Dict[str, None] = {}
    for key in ("motor_travel_measured", "joint_encoder_calibration",
                "joint_roms_measured", "drive_current_measured", "fingerprint"):
        for joint in (calibration.get(key) or {}):
            seen.setdefault(str(joint), None)
    for joint in _range_roms(joint_ranges):
        seen.setdefault(str(joint), None)
    for joint in (_map_doc(joint_ranges) or {}).get("knots") or {}:
        seen.setdefault(str(joint), None)
    return sorted(seen)


def _map_doc(joint_ranges: Optional[Mapping[str, Any]]) -> Optional[Mapping[str, Any]]:
    """The joint map beside the ranges, when it is one section 18 can carry."""
    doc = (joint_ranges or {}).get("joint_map")
    if not isinstance(doc, Mapping) or not _range_roms(joint_ranges):
        return None
    if doc.get("format") != 1 or doc.get("kind") not in _MAP_KIND_CODES \
            or not isinstance(doc.get("knots"), Mapping) or not isinstance(doc.get("offsets"), Mapping):
        return None
    problem = _map_problem(doc)
    if problem:
        logger.warning("the joint map beside the ranges is left off the board: %s", problem)
        return None
    return doc


def _map_problem(doc: Mapping[str, Any]) -> Optional[str]:
    """Why section 18 cannot carry ``doc`` faithfully, or ``None`` (structure and numbers only;
    orca_core.joint_map judges the map itself where it is put in force)."""
    import math

    def number(v):
        return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(float(v))
    knots, offsets = doc["knots"], doc["offsets"]
    if not knots or set(map(str, knots)) != set(map(str, offsets)):
        return "its knots and offsets name different joints"
    if not all(number(v) for v in list(knots.values()) + list(offsets.values())):
        return "a knot or offset is not a finite number"
    for name in ("lin", "hinge"):
        part = doc.get(name) or {}
        if not isinstance(part, Mapping):
            return f"its {name} terms are not a mapping"
        for j, row in part.items():
            if str(j) not in map(str, knots) or not isinstance(row, Mapping):
                return f"its {name} terms of {j} do not belong to a joint of the map"
            for p, w in row.items():
                if str(p) not in map(str, knots) or not number(w):
                    return f"its {name} term {j} <- {p} is not a finite number on a joint of the map"
    return None


def _pack_joint_map(doc: Mapping[str, Any], index: Mapping[str, int]) -> Optional[bytes]:
    """Section 18 for ``doc`` (a ``joint_map`` document), joints by ``index``."""
    records = []
    lin, hinge = doc.get("lin") or {}, doc.get("hinge") or {}
    named = set(map(str, doc["knots"])) | {str(p) for part in (lin, hinge) for row in part.values()
                                           for p in (row or {})}
    if not named <= set(index):
        # A map is fitted as a whole: one missing a joint is not carried at all.
        logger.warning("the joint map names %s, which the store's joint names do not hold; "
                       "it is left off the board", ", ".join(sorted(named - set(index))))
        return None
    for joint in sorted(doc["knots"]):
        terms = b""
        for part in (lin, hinge):
            row = part.get(joint) or {}
            pairs = [(index[str(p)], float(w)) for p, w in sorted(row.items())]
            if len(pairs) > 0xFF:
                raise BoardStoreError(f"joint map row {joint} has {len(pairs)} terms, max 255")
            terms += struct.pack("<B", len(pairs)) + b"".join(struct.pack("<Bd", i, w) for i, w in pairs)
        records.append(struct.pack("<Bdd", index[str(joint)], float(doc["knots"][joint]),
                                   float(doc["offsets"][joint])) + terms)
    if not records:
        return None
    body = struct.pack("<BB", int(doc["format"]), _MAP_KIND_CODES[doc["kind"]]) \
        + _short_text(doc.get("shape")) + b"".join(records)
    return _section(SEC_JOINT_MAP, len(records), body)


def _range_roms(joint_ranges: Optional[Mapping[str, Any]]) -> Dict[str, Tuple[float, float]]:
    """The ``[lo, hi]`` pairs of ``joint_ranges``; anything else is left out."""
    roms = (joint_ranges or {}).get("joint_roms") or {}
    if not isinstance(roms, Mapping):
        return {}
    pairs = {str(joint): _limits(rom) for joint, rom in roms.items()}
    return {joint: pair for joint, pair in pairs.items() if pair is not None}


def _short_text(value: Any) -> bytes:
    """``value`` as a u8-length-prefixed ASCII string, cut to 255 bytes."""
    text = str(value or "").encode("ascii", "replace")[:0xFF]
    return struct.pack("<B", len(text)) + text


def _read_short_text(body: bytes, cursor: int) -> Tuple[str, int]:
    length = body[cursor]
    cursor += 1
    if cursor + length > len(body):
        raise BoardStoreError("a text field runs past its section")
    return body[cursor:cursor + length].decode("ascii", "replace"), cursor + length


def _read_name_table(body: bytes) -> List[str]:
    names: List[str] = []
    cursor = 0
    while cursor < len(body):
        length = body[cursor]
        cursor += 1
        names.append(body[cursor:cursor + length].decode("ascii", "replace"))
        cursor += length
    return names


def _section(type_code: int, count: int, body: bytes) -> bytes:
    if count > 0xFF:
        raise BoardStoreError(f"section {type_code} has {count} records, max 255")
    if len(body) > 0xFFFF:
        raise BoardStoreError(f"section {type_code} body is {len(body)} bytes, max 65535")
    return struct.pack(_SECTION_FMT, type_code, count, len(body)) + body


def _pack_identity(identity: BoardIdentity) -> bytes:
    side = {"left": ord("L"), "right": ord("R")}.get(
        (identity.side or "").lower(), _UNSET_U8
    )
    serial = (identity.serial or "").encode("ascii")
    if len(serial) > 0xFF:
        raise BoardStoreError("the serial is longer than 255 bytes")
    body = struct.pack(
        "<BBHB",
        side,
        _UNSET_U8 if identity.hw_version is None else int(identity.hw_version),
        0 if identity.config is None else int(identity.config),
        len(serial),
    ) + serial
    return _section(SEC_IDENTITY, 1, body)


def _unpack_identity(body: bytes) -> BoardIdentity:
    side_raw, hw, config, serial_len = struct.unpack_from("<BBHB", body, 0)
    serial = body[struct.calcsize("<BBHB"):][:serial_len].decode("ascii", "replace")
    return BoardIdentity(
        side={ord("L"): "left", ord("R"): "right"}.get(side_raw),
        hw_version=None if hw == _UNSET_U8 else hw,
        config=config or None,
        serial=serial or None,
    )


def _pack_by_motor(type_code: int, mapping: Mapping[Any, Any], fmt: str,
                   values) -> Optional[bytes]:
    records = []
    for motor_id in sorted(mapping, key=int):
        payload = values(mapping[motor_id])
        if payload is None:
            continue
        records.append(struct.pack(fmt, int(motor_id), *payload))
    if not records:
        return None
    return _section(type_code, len(records), b"".join(records))


def _pack_by_joint(type_code: int, mapping: Mapping[str, Any], index: Mapping[str, int],
                   fmt: str, values) -> Optional[bytes]:
    records = []
    for joint in sorted(mapping):
        payload = values(mapping[joint])
        if payload is None:
            continue
        records.append(struct.pack(fmt, index[str(joint)], *payload))
    if not records:
        return None
    return _section(type_code, len(records), b"".join(records))


def _limits(value: Any) -> Optional[Tuple[float, float]]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        return None
    if value[0] is None or value[1] is None:
        return None
    return float(value[0]), float(value[1])


def check_packable(joints: Sequence[str], motor_ids: Sequence[Any]) -> None:
    """Raise ``BoardStoreError`` when a hand with these joints and motors could
    not keep its calibration on a board, so a caller can say so before a run
    rather than after it."""
    names = [str(j) for j in joints]
    if len(names) > 0xFF:
        raise BoardStoreError(f"{len(names)} joints; a board store names at most 255")
    for name in names:
        try:
            encoded = name.encode("ascii")
        except UnicodeEncodeError:
            raise BoardStoreError(f"joint name {name!r} is not plain ASCII") from None
        if len(encoded) > 0xFF:
            raise BoardStoreError(f"joint name {name[:20]!r}... is longer than 255 bytes")
    for motor_id in motor_ids:
        if isinstance(motor_id, bool) or not isinstance(motor_id, int) or not 0 <= motor_id <= 0xFF:
            raise BoardStoreError(f"motor ID {motor_id!r} is outside 0-255")


def pack(
    calibration: Mapping[str, Any],
    *,
    identity: BoardIdentity = BoardIdentity(),
    sequence: int = 1,
    joints: Optional[Sequence[str]] = None,
    slot_bytes: int = SLOT_BYTES,
    joint_ranges: Optional[Mapping[str, Any]] = None,
    units: Optional[Mapping[str, Mapping[str, Any]]] = None,
    carry: Sequence[RawSection] = (),
) -> bytes:
    """Encode a calibration document and an identity into one slot's bytes.

    ``calibration`` is the mapping ``calibration.yaml`` holds, with the touch
    zero's keys. Sections the hand does not have are left out rather than
    zero-filled, so the result is as small as that hand's data. ``joint_ranges``
    (the mapping a ``joint_ranges.yaml`` holds) goes into section 16, and its
    ``joint_map`` into section 18; ``None`` leaves them out. ``units`` (``{unit: {"measured_at", "chosen_at", "source"}}``)
    goes into section 17; ``None`` leaves it out. ``carry`` (a store's
    ``unknown_sections``) is packed after them byte for byte; a type this
    version owns is refused there, since it would be stored twice.

    Raises:
        StoreFullError: when the result would not fit ``slot_bytes``. The
            size is measured, never assumed: pack first, then compare.
        BoardStoreError: anything else the encoding cannot hold (a joint name
            that is not ASCII, a motor ID above 255, a malformed value).
    """
    try:
        return _pack(calibration, identity, sequence, joints, slot_bytes, joint_ranges, units,
                     tuple(carry))
    except BoardStoreError:
        raise
    except (struct.error, KeyError, TypeError, ValueError) as exc:
        raise BoardStoreError(f"this calibration cannot be packed ({exc})") from exc


def _pack(calibration, identity, sequence, joints, slot_bytes, joint_ranges, units=None,
          carry=()) -> bytes:
    owned = sorted({raw.type_code for raw in carry} & KNOWN_SECTIONS)
    if owned:
        raise BoardStoreError(f"section type(s) {', '.join(map(str, owned))} are built here, "
                              "not carried")
    names = [str(j) for j in (joints if joints is not None
                              else _joint_order(calibration, joint_ranges))]
    motors = {int(m) for key in ("joint_to_motor_ratios", "motor_limits")
              for m in (calibration.get(key) or {})}
    check_packable(names, sorted(motors))
    index = {name: i for i, name in enumerate(names)}

    sections: List[bytes] = [_pack_identity(identity)]

    if names:
        sections.append(_name_table(SEC_JOINT_NAMES, names))

    ratios = calibration.get("joint_to_motor_ratios") or {}
    packed = _pack_by_motor(SEC_RATIOS, ratios, "<Bd",
                            lambda v: None if v is None else (float(v),))
    if packed:
        sections.append(packed)

    packed = _pack_by_motor(SEC_MOTOR_LIMITS, calibration.get("motor_limits") or {},
                            "<Bdd", _limits)
    if packed:
        sections.append(packed)

    packed = _pack_by_joint(SEC_TRAVEL, calibration.get("motor_travel_measured") or {},
                            index, "<Bd", lambda v: None if v is None else (float(v),))
    if packed:
        sections.append(packed)

    packed = _pack_by_joint(
        SEC_ENCODER_ANCHORS, calibration.get("joint_encoder_calibration") or {}, index,
        "<BH",
        lambda v: None if not isinstance(v, Mapping) or v.get("enc_at_anchor_count") is None
        else (int(v["enc_at_anchor_count"]),),
    )
    if packed:
        sections.append(packed)

    packed = _pack_by_joint(SEC_ROMS_MEASURED, calibration.get("joint_roms_measured") or {},
                            index, "<Bdd", _limits)
    if packed:
        sections.append(packed)

    packed = _pack_by_joint(
        SEC_DRIVE_CURRENTS, calibration.get("drive_current_measured") or {}, index, "<Bdd",
        lambda v: None if not isinstance(v, Mapping)
        or v.get("flex") is None or v.get("extend") is None
        else (float(v["flex"]), float(v["extend"])),
    )
    if packed:
        sections.append(packed)

    fingers = _finger_order(calibration)
    if fingers:
        finger_index = {name: i for i, name in enumerate(fingers)}
        sections.append(_name_table(SEC_FINGER_NAMES, fingers))

        gates = calibration.get("taxel_noise_gates") or {}
        records = []
        for finger in sorted(gates):
            values = [float(v) for v in (gates[finger] or [])]
            records.append(struct.pack("<BH", finger_index[str(finger)], len(values))
                           + struct.pack(f"<{len(values)}f", *values))
        if records:
            sections.append(_section(SEC_TAXEL_GATES, len(records), b"".join(records)))

        offsets = calibration.get("sensor_offsets") or {}
        records = []
        for finger in sorted(offsets):
            rows = offsets[finger] or []
            flat = [float(v) for row in rows for v in row]
            records.append(struct.pack("<BH", finger_index[str(finger)], len(rows))
                           + struct.pack(f"<{len(flat)}f", *flat))
        if records:
            sections.append(_section(SEC_SENSOR_OFFSETS, len(records), b"".join(records)))

        resultants = calibration.get("resultant_offsets") or {}
        records = []
        for finger in sorted(resultants):
            values = [float(v) for v in (resultants[finger] or [])]
            records.append(struct.pack("<BH", finger_index[str(finger)], len(values))
                           + struct.pack(f"<{len(values)}f", *values))
        if records:
            sections.append(
                _section(SEC_RESULTANT_OFFSETS, len(records), b"".join(records))
            )

    stamp_at = str(calibration.get("calibrated_at") or "").encode("ascii", "replace")[:255]
    if calibration.get("sequence") is not None or stamp_at:
        body = struct.pack("<IB", int(calibration.get("sequence") or 0) & 0xFFFFFFFF,
                           len(stamp_at)) + stamp_at
        sections.append(_section(SEC_STAMP, 1, body))

    prints = calibration.get("fingerprint") or {}
    records = []
    for joint in sorted(prints):
        if str(joint) not in index:
            continue
        text = str(prints[joint]).encode("ascii", "replace")[:255]
        records.append(struct.pack("<BB", index[str(joint)], len(text)) + text)
    if records:
        sections.append(_section(SEC_FINGERPRINT, len(records), b"".join(records)))

    frame = _ROM_FRAME_CODES.get(str(calibration.get("rom_frame") or ""))
    if frame:
        sections.append(_section(SEC_ROM_FRAME, 1, struct.pack("<B", frame)))

    roms = _range_roms(joint_ranges)
    records = [struct.pack("<Bdd", index[joint], *roms[joint])
               for joint in sorted(roms) if joint in index]
    if records:
        body = (_short_text(joint_ranges.get("measured_at"))
                + _short_text(joint_ranges.get("source")) + b"".join(records))
        sections.append(_section(SEC_JOINT_RANGES, len(records), body))
        mapped = _map_doc(joint_ranges)
        if mapped is not None:
            packed = _pack_joint_map(mapped, index)
            if packed:
                sections.append(packed)

    records = [struct.pack("<B", _UNIT_CODES[unit]) + _short_text(stamp.get("measured_at"))
               + _short_text(stamp.get("chosen_at")) + _short_text(stamp.get("source"))
               for unit, stamp in sorted((units or {}).items(), key=lambda kv: _UNIT_CODES[kv[0]])]
    if records:
        sections.append(_section(SEC_UNIT_STAMPS, len(records), b"".join(records)))

    carried = [_section(raw.type_code, raw.count, bytes(raw.body)) for raw in carry]
    sections.extend(carried)
    if len(sections) > 0xFF:
        raise StoreFullError(
            f"the store would hold {len(sections)} sections"
            + (f" ({len(carried)} of them carried over unchanged)" if carried else "")
            + "; the header counts at most 255")

    flags = 0
    if calibration.get("calibrated"):
        flags |= FLAG_CALIBRATED
    if calibration.get("wrist_calibrated"):
        flags |= FLAG_WRIST_CALIBRATED

    payload = b"".join(sections)
    if len(payload) > 0xFFFF:
        raise StoreFullError(
            f"the payload is {len(payload)} bytes; the length field holds 65535"
        )
    header = struct.pack(_HEADER_FMT, MAGIC, LAYOUT_VERSION, len(sections), flags,
                         int(sequence) & 0xFFFFFFFF, len(payload), 0)
    blob = header[:-2] + struct.pack("<H", crc16(header[:-2] + payload)) + payload
    if len(blob) > slot_bytes:
        kept = (f", {sum(map(len, carried))} of them in section(s) of type "
                f"{', '.join(map(str, sorted({raw.type_code for raw in carry})))} carried over unchanged"
                if carried else "")
        raise StoreFullError(
            f"the packed store is {len(blob)} bytes{kept}, and the slot holds "
            f"{slot_bytes}; it needs {len(blob) - slot_bytes} bytes more room"
        )
    return blob


def unpack(blob: bytes) -> BoardStore:
    """Decode a slot's bytes. Raises ``BoardStoreError`` on anything untrusted.

    A blank slot (all 0xFF) and a slot written by a newer layout both raise,
    rather than being half-believed.
    """
    if len(blob) < HEADER_BYTES:
        raise BoardStoreError(f"{len(blob)} bytes is shorter than the {HEADER_BYTES}-byte header")
    magic, version, section_count, flags, sequence, payload_len, crc = struct.unpack_from(
        _HEADER_FMT, blob, 0
    )
    if magic != MAGIC:
        raise BoardStoreError(f"magic is {magic!r}, not {MAGIC!r}")
    if version > LAYOUT_VERSION:
        raise BoardStoreError(
            f"layout version {version} is newer than this reader's {LAYOUT_VERSION}"
        )
    end = HEADER_BYTES + payload_len
    if len(blob) < end:
        raise BoardStoreError(
            f"the header declares {payload_len} payload bytes, {len(blob) - HEADER_BYTES} present"
        )
    payload = blob[HEADER_BYTES:end]
    want = crc16(blob[:HEADER_BYTES - 2] + payload)
    if crc != want:
        raise BoardStoreError(f"CRC is 0x{crc:04X}, the bytes give 0x{want:04X}")
    try:
        return _decode(payload, section_count, flags, sequence)
    except (struct.error, IndexError) as exc:
        # A CRC-valid store whose sections do not hold what their type says.
        raise BoardStoreError(f"a section does not hold what its type says ({exc})") from exc


# The section types this reader decodes (names tables and the identity aside);
# any other is skipped.
_DECODED = frozenset({
    SEC_RATIOS, SEC_MOTOR_LIMITS, SEC_TRAVEL, SEC_ENCODER_ANCHORS, SEC_ROMS_MEASURED,
    SEC_DRIVE_CURRENTS, SEC_ROM_FRAME, SEC_TAXEL_GATES, SEC_SENSOR_OFFSETS,
    SEC_RESULTANT_OFFSETS, SEC_STAMP, SEC_FINGERPRINT, SEC_JOINT_RANGES, SEC_UNIT_STAMPS,
    SEC_JOINT_MAP,
})


def _decode(payload: bytes, section_count: int, flags: int,
            sequence: int) -> BoardStore:
    calibration: Dict[str, Any] = {
        "calibrated": bool(flags & FLAG_CALIBRATED),
        "wrist_calibrated": bool(flags & FLAG_WRIST_CALIBRATED),
    }
    identity = BoardIdentity()
    joint_ranges: Optional[Dict[str, Any]] = None
    units: Optional[Dict[str, Dict[str, Any]]] = None
    joint_map: Optional[Dict[str, Any]] = None
    names: List[str] = []
    fingers: List[str] = []
    pending: List[Tuple[int, int, bytes]] = []
    unknown: List[RawSection] = []

    offset = 0
    for _ in range(section_count):
        if offset + _SECTION_BYTES > len(payload):
            raise BoardStoreError("a section header runs past the payload")
        type_code, count, body_len = struct.unpack_from(_SECTION_FMT, payload, offset)
        offset += _SECTION_BYTES
        if offset + body_len > len(payload):
            raise BoardStoreError(f"section {type_code} runs past the payload")
        body = payload[offset:offset + body_len]
        offset += body_len
        if type_code == SEC_IDENTITY:
            identity = _unpack_identity(body)
        elif type_code == SEC_JOINT_NAMES:
            names.extend(_read_name_table(body))
        elif type_code == SEC_FINGER_NAMES:
            fingers.extend(_read_name_table(body))
        elif type_code in _DECODED:
            pending.append((type_code, count, body))
        elif type_code not in KNOWN_SECTIONS:
            # A newer writer's: not read here, but kept for the next push to carry.
            unknown.append(RawSection(type_code, count, bytes(body)))

    def joint(idx: int) -> str:
        if idx >= len(names):
            raise BoardStoreError(f"joint index {idx} with only {len(names)} names stored")
        return names[idx]

    def finger(idx: int) -> str:
        if idx >= len(fingers):
            raise BoardStoreError(
                f"fingertip index {idx} with only {len(fingers)} names stored"
            )
        return fingers[idx]

    def per_finger(body: bytes, width: int):
        """Walk ``(finger, count, count*width floats)`` records."""
        cursor = 0
        while cursor < len(body):
            idx, count = struct.unpack_from("<BH", body, cursor)
            cursor += struct.calcsize("<BH")
            floats = count * width
            values = struct.unpack_from(f"<{floats}f", body, cursor)
            cursor += 4 * floats
            yield finger(idx), count, list(values)

    for type_code, count, body in pending:
        if type_code == SEC_RATIOS:
            calibration["joint_to_motor_ratios"] = {
                mid: value for mid, value in struct.iter_unpack("<Bd", body)
            }
        elif type_code == SEC_MOTOR_LIMITS:
            calibration["motor_limits"] = {
                mid: [lower, upper] for mid, lower, upper in struct.iter_unpack("<Bdd", body)
            }
        elif type_code == SEC_TRAVEL:
            calibration["motor_travel_measured"] = {
                joint(idx): value for idx, value in struct.iter_unpack("<Bd", body)
            }
        elif type_code == SEC_ENCODER_ANCHORS:
            calibration["joint_encoder_calibration"] = {
                joint(idx): {"enc_at_anchor_count": value}
                for idx, value in struct.iter_unpack("<BH", body)
            }
        elif type_code == SEC_ROMS_MEASURED:
            calibration["joint_roms_measured"] = {
                joint(idx): [lower, upper]
                for idx, lower, upper in struct.iter_unpack("<Bdd", body)
            }
        elif type_code == SEC_DRIVE_CURRENTS:
            calibration["drive_current_measured"] = {
                joint(idx): {"flex": flex, "extend": extend}
                for idx, flex, extend in struct.iter_unpack("<Bdd", body)
            }
        elif type_code == SEC_TAXEL_GATES:
            calibration["taxel_noise_gates"] = {
                name: values for name, _, values in per_finger(body, 1)
            }
        elif type_code == SEC_SENSOR_OFFSETS:
            calibration["sensor_offsets"] = {
                name: [values[i * 3:i * 3 + 3] for i in range(count)]
                for name, count, values in per_finger(body, 3)
            }
        elif type_code == SEC_RESULTANT_OFFSETS:
            calibration["resultant_offsets"] = {
                name: values for name, _, values in per_finger(body, 1)
            }
        elif type_code == SEC_STAMP:
            stamp_sequence, length = struct.unpack_from("<IB", body, 0)
            calibration["sequence"] = stamp_sequence
            at = body[5:5 + length].decode("ascii", "replace")
            if at:
                calibration["calibrated_at"] = at
        elif type_code == SEC_FINGERPRINT:
            prints = {}
            cursor = 0
            while cursor < len(body):
                idx, length = struct.unpack_from("<BB", body, cursor)
                cursor += 2
                prints[joint(idx)] = body[cursor:cursor + length].decode("ascii", "replace")
                cursor += length
            calibration["fingerprint"] = prints
        elif type_code == SEC_ROM_FRAME:
            frame = _ROM_FRAMES.get(body[0] if body else 0)
            if frame:
                calibration["rom_frame"] = frame
        elif type_code == SEC_JOINT_RANGES:
            joint_ranges = _decode_joint_ranges(body, joint)
        elif type_code == SEC_UNIT_STAMPS:
            units = _decode_unit_stamps(body)
        elif type_code == SEC_JOINT_MAP:
            joint_map = _decode_joint_map(body, joint)

    if joint_ranges is not None and joint_map is not None:
        joint_ranges["joint_map"] = joint_map

    return BoardStore(
        calibration=calibration,
        identity=identity,
        sequence=sequence,
        joint_ranges=joint_ranges,
        units=units,
        unknown_sections=tuple(unknown),
    )


_unreadable_ranges_said: set = set()


def _decode_joint_ranges(body: bytes, joint) -> Optional[Dict[str, Any]]:
    """Section 16, or ``None`` when it does not hold what it should: unreadable
    ranges are dropped on their own, never the rest of the store."""
    try:
        measured_at, cursor = _read_short_text(body, 0)
        source, cursor = _read_short_text(body, cursor)
        roms = {joint(idx): [lo, hi]
                for idx, lo, hi in struct.iter_unpack("<Bdd", body[cursor:])}
    except (struct.error, IndexError, BoardStoreError) as exc:
        if str(exc) not in _unreadable_ranges_said:
            _unreadable_ranges_said.add(str(exc))
            logger.warning("the joint ranges in this board store cannot be read (%s); "
                           "the rest of the store is used without them", exc)
        return None
    return {"measured_at": measured_at or None, "source": source or None, "joint_roms": roms}


def _decode_joint_map(body: bytes, joint) -> Optional[Dict[str, Any]]:
    """Section 18, or ``None`` when it does not hold a map this reader knows:
    the ranges of section 16 are then used as straight lines, the rest of the
    store as it is."""
    try:
        fmt, kind = struct.unpack_from("<BB", body, 0)
        if fmt != 1 or kind not in _MAP_KINDS:
            raise BoardStoreError(f"map format {fmt}, kind {kind}: not one this reader knows")
        shape, cursor = _read_short_text(body, 2)
        knots, offsets, lin, hinge = {}, {}, {}, {}
        while cursor < len(body):
            idx, knot, offset = struct.unpack_from("<Bdd", body, cursor)
            cursor += struct.calcsize("<Bdd")
            name = joint(idx)
            knots[name], offsets[name] = knot, offset
            for part in (lin, hinge):
                count = body[cursor]
                cursor += 1
                row = {}
                for _ in range(count):
                    p, w = struct.unpack_from("<Bd", body, cursor)
                    cursor += struct.calcsize("<Bd")
                    row[joint(p)] = w
                if row:
                    part[name] = row
    except (struct.error, IndexError, BoardStoreError) as exc:
        if str(exc) not in _unreadable_ranges_said:
            _unreadable_ranges_said.add(str(exc))
            logger.warning("the joint map in this board store cannot be read (%s); its joint "
                           "ranges are used as straight lines", exc)
        return None
    doc: Dict[str, Any] = {"format": fmt, "kind": _MAP_KINDS[kind]}
    if shape:
        doc["shape"] = shape
    doc.update({"knots": knots, "offsets": offsets, "lin": lin, "hinge": hinge})
    return doc


def _decode_unit_stamps(body: bytes) -> Optional[Dict[str, Dict[str, Any]]]:
    """Section 17, or ``None`` when it does not hold what it should (the units
    are then dated as without it); a unit this reader does not know is skipped."""
    units: Dict[str, Dict[str, Any]] = {}
    try:
        cursor = 0
        while cursor < len(body):
            code = body[cursor]
            measured_at, cursor = _read_short_text(body, cursor + 1)
            chosen_at, cursor = _read_short_text(body, cursor)
            source, cursor = _read_short_text(body, cursor)
            if code in _UNIT_NAMES:
                units[_UNIT_NAMES[code]] = {"measured_at": measured_at or None,
                                            "chosen_at": chosen_at or None, "source": source or None}
    except (IndexError, BoardStoreError) as exc:
        logger.warning("the unit dates in this board store cannot be read (%s); the store is "
                       "dated as one without them", exc)
        return None
    return units
