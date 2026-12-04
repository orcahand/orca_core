"""The on-board store's encoding: what it keeps, what it refuses, what it costs.

Sizes here are measured by packing, never asserted from a constant — a hand's
calibration is as big as that hand's data, and a new joint count or a new
section should fail this suite rather than a board.
"""

import struct

import pytest

from orca_core.board_store import (
    FLAG_CALIBRATED,
    FLAG_WRIST_CALIBRATED,
    HEADER_BYTES,
    LAYOUT_VERSION,
    MAGIC,
    SLOT_BYTES,
    BoardIdentity,
    BoardStoreError,
    crc16,
    pack,
    unpack,
)
from orca_core.hand_config import load_config

JOINTS = ["thumb_cmc", "thumb_abd", "thumb_mcp", "thumb_dip", "index_abd", "index_mcp",
          "index_pip", "middle_abd", "middle_mcp", "middle_pip", "ring_abd", "ring_mcp",
          "ring_pip", "pinky_abd", "pinky_mcp", "pinky_pip", "wrist"]


def _packed_size(calibration, **kwargs):
    return len(pack(calibration, slot_bytes=1 << 30, **kwargs))


def taxel_counts():
    """Taxels per fingertip, from the packaged geometry rather than a constant."""
    from orca_core.hardware.sensing.taxel_geometry import load_all_taxel_geometry

    return {finger: geo.num_taxels for finger, geo in load_all_taxel_geometry().items()}


def tactile_document(counts=None):
    """What a touch hand adds: a gate and a 3-vector offset for every taxel."""
    counts = taxel_counts() if counts is None else counts
    return {
        "taxel_noise_gates": {f: [0.1] * n for f, n in counts.items()},
        "sensor_offsets": {f: [[0.0, 0.0, 0.0]] * n for f, n in counts.items()},
        "resultant_offsets": {f: [0.0, 0.0, 0.0] for f in counts},
    }


def full_document(joints=JOINTS, motors=17):
    """Every section populated — the most a hand of this size can hold."""
    return {
        "joint_to_motor_ratios": {m: 0.0123456789012345 + m for m in range(1, motors + 1)},
        "motor_limits": {m: [-1.1570817232131958, 1.851668119430542]
                         for m in range(1, motors + 1)},
        "calibrated": True,
        "wrist_calibrated": True,
        "motor_travel_measured": {j: 131.66 for j in joints},
        "joint_encoder_calibration": {j: {"enc_at_anchor_count": 11655} for j in joints},
        "joint_roms_measured": {j: [-58.14208984375, 35.0] for j in joints},
        "drive_current_measured": {j: {"flex": 242.3, "extend": 152.1} for j in joints},
        "rom_frame": "anchor",
        "sequence": 4294967295,
        "calibrated_at": "2026-11-13T10:00:00Z",
        "fingerprint": {j: "+17 extend,flex" for j in joints},
    }


class TestTheRoundTrip:
    def test_a_full_document_comes_back_intact(self):
        doc = full_document()
        got = unpack(pack(doc)).calibration
        assert got == doc

    def test_floats_come_back_bit_exact(self):
        """float64, so a mirrored file equals what calibration produced."""
        doc = {"joint_to_motor_ratios": {1: 0.03230279509178986},
               "motor_limits": {1: [4.491495609283447, 6.309262752532959]}}
        got = unpack(pack(doc)).calibration
        assert got["joint_to_motor_ratios"][1] == 0.03230279509178986
        assert got["motor_limits"][1] == [4.491495609283447, 6.309262752532959]

    def test_a_motors_only_hand_carries_no_empty_sections(self):
        doc = {"joint_to_motor_ratios": {1: 0.02}, "motor_limits": {1: [0.0, 1.0]},
               "calibrated": False, "wrist_calibrated": False}
        got = unpack(pack(doc)).calibration
        assert got == doc
        assert "joint_encoder_calibration" not in got
        assert _packed_size(doc) < _packed_size(full_document())

    def test_an_uncalibrated_motor_is_absent_rather_than_null(self):
        """Absent means uncalibrated, which is how the yaml loader reads it too."""
        doc = {"motor_limits": {1: [0.0, 1.0], 2: [None, None]}}
        assert unpack(pack(doc)).calibration["motor_limits"] == {1: [0.0, 1.0]}

    def test_the_flags_carry_both_calibration_bits(self):
        for calibrated in (False, True):
            for wrist in (False, True):
                doc = {"calibrated": calibrated, "wrist_calibrated": wrist}
                got = unpack(pack(doc)).calibration
                assert got["calibrated"] is calibrated
                assert got["wrist_calibrated"] is wrist

    def test_the_rom_frame_survives(self):
        for frame in ("anchor", "centered"):
            assert unpack(pack({"rom_frame": frame})).calibration["rom_frame"] == frame

    def test_an_unknown_rom_frame_is_dropped_not_guessed(self):
        assert "rom_frame" not in unpack(pack({"rom_frame": "sideways"})).calibration


class TestTheStampAndFingerprint:
    """What lets a board copy be compared with, and checked like, a computer's file."""

    def test_they_round_trip(self):
        doc = {"motor_limits": {1: [0.0, 1.0]}, "sequence": 7,
               "calibrated_at": "2026-11-13T10:00:00Z",
               "fingerprint": {"index_mcp": "+3 extend,flex", "wrist": "-1 extend,flex"}}
        got = unpack(pack(doc)).calibration
        assert got["sequence"] == 7
        assert got["calibrated_at"] == "2026-11-13T10:00:00Z"
        assert got["fingerprint"] == doc["fingerprint"]

    def test_the_calibration_s_sequence_is_not_the_slot_s(self):
        """Two counters: which calibration this is, and which slot write won."""
        store = unpack(pack({"sequence": 7, "calibrated_at": "2026-11-13T10:00:00Z"}, sequence=42))
        assert store.calibration["sequence"] == 7
        assert store.sequence == 42

    def test_a_store_without_them_reads_without_them(self):
        got = unpack(pack({"motor_limits": {1: [0.0, 1.0]}})).calibration
        assert "calibrated_at" not in got and "fingerprint" not in got


class TestTheIdentity:
    def test_a_provisioned_identity_round_trips(self):
        identity = BoardIdentity(side="left", hw_version=21, config=2500, serial="ser-0000")
        got = unpack(pack({}, identity=identity)).identity
        assert got == identity
        assert got.provisioned

    def test_an_unprovisioned_board_reports_nothing_rather_than_defaults(self):
        got = unpack(pack({})).identity
        assert (got.side, got.hw_version, got.config, got.serial) == (None, None, None, None)
        assert not got.provisioned

    def test_the_longest_serial_fits(self):
        identity = BoardIdentity(side="right", serial="A" * 20)
        assert unpack(pack({}, identity=identity)).identity.serial == "A" * 20

    def test_the_sequence_number_is_what_picks_a_slot(self):
        assert unpack(pack({}, sequence=7)).sequence == 7
        assert unpack(pack({}, sequence=0xFFFFFFFF)).sequence == 0xFFFFFFFF


class TestWhatItRefuses:
    def test_a_blank_slot(self):
        with pytest.raises(BoardStoreError, match="magic"):
            unpack(b"\xff" * SLOT_BYTES)

    def test_a_flipped_bit_anywhere_in_the_payload(self):
        blob = bytearray(pack(full_document()))
        blob[HEADER_BYTES + 5] ^= 0x01
        with pytest.raises(BoardStoreError, match="CRC"):
            unpack(bytes(blob))

    def test_a_flipped_bit_in_the_header(self):
        """The CRC covers the header too, so a corrupt length is caught."""
        blob = bytearray(pack(full_document()))
        blob[8] ^= 0x01  # sequence number
        with pytest.raises(BoardStoreError, match="CRC"):
            unpack(bytes(blob))

    def test_a_truncated_blob(self):
        blob = pack(full_document())
        with pytest.raises(BoardStoreError):
            unpack(blob[:HEADER_BYTES + 10])

    def test_something_shorter_than_a_header(self):
        with pytest.raises(BoardStoreError, match="header"):
            unpack(b"OHC1")

    def test_a_layout_this_reader_does_not_know(self):
        blob = bytearray(pack({}))
        blob[4] = LAYOUT_VERSION + 1
        struct.pack_into("<H", blob, 14, 0)
        payload = bytes(blob[HEADER_BYTES:])
        struct.pack_into("<H", blob, 14, crc16(bytes(blob[:14]) + payload))
        with pytest.raises(BoardStoreError, match="newer"):
            unpack(bytes(blob))

    def test_a_joint_index_with_no_name_behind_it(self):
        doc = {"motor_travel_measured": {"index_mcp": 1.0}}
        blob = bytearray(pack(doc, joints=["index_mcp"]))
        # Point the travel record at a joint that was never named.
        body_at = blob.index(struct.pack("<Bd", 0, 1.0))
        blob[body_at] = 9
        payload = bytes(blob[HEADER_BYTES:])
        struct.pack_into("<H", blob, 14, crc16(bytes(blob[:14]) + payload))
        with pytest.raises(BoardStoreError, match="joint index"):
            unpack(bytes(blob))


class TestRoomToGrow:
    def test_an_unknown_section_is_skipped(self):
        """An older reader must not choke on a section added later."""
        blob = bytearray(pack({"calibrated": True}))
        count = blob[5]
        extra = struct.pack("<BBH", 200, 1, 4) + b"\xde\xad\xbe\xef"
        payload = bytes(blob[HEADER_BYTES:]) + extra
        blob[5] = count + 1
        struct.pack_into("<H", blob, 12, len(payload))
        struct.pack_into("<H", blob, 14, crc16(bytes(blob[:14]) + payload))
        store = unpack(bytes(blob[:HEADER_BYTES]) + payload)
        assert store.calibration["calibrated"] is True

    def test_a_document_too_big_is_refused_with_both_sizes(self):
        doc = full_document(joints=[f"j{i:02d}" for i in range(200)], motors=200)
        with pytest.raises(BoardStoreError) as caught:
            pack(doc, slot_bytes=512)
        message = str(caught.value)
        assert "512" in message and "more room" in message

    def test_the_size_is_measured_not_assumed(self):
        small = _packed_size({"calibrated": True})
        large = _packed_size(full_document())
        assert small < large < SLOT_BYTES


def joint_ranges(joints=JOINTS, source="camera rig, sessions s1, s2, calibration run2"):
    return {"measured_at": "2026-11-20T09:30:00Z", "source": source,
            "joint_roms": {j: [-17.123456789012345, 93.98765432109876] for j in joints}}


class TestTheJointRanges:
    """Section 16: ranges measured on the hand, kept beside the calibration."""

    def test_they_round_trip_bit_exact_and_apart_from_the_calibration(self):
        doc, ranges = full_document(), joint_ranges()
        store = unpack(pack(doc, joint_ranges=ranges))
        assert store.joint_ranges == ranges
        assert store.calibration == doc

    def test_a_store_without_them_has_none(self):
        assert unpack(pack(full_document())).joint_ranges is None
        assert unpack(pack({}, joint_ranges={"measured_at": "x", "joint_roms": {}})).joint_ranges is None

    def test_their_joints_join_the_name_table(self):
        """A motors-only calibration names no joints; the ranges bring their own."""
        store = unpack(pack({"motor_limits": {1: [0.0, 1.0]}},
                            joint_ranges=joint_ranges(joints=["index_mcp"])))
        assert store.joint_ranges["joint_roms"] == {
            "index_mcp": [-17.123456789012345, 93.98765432109876]}

    def test_a_range_that_is_not_a_pair_is_left_out(self):
        ranges = {"joint_roms": {"index_mcp": [0.0, 90.0], "index_pip": [None, 1.0],
                                 "wrist": "0, 90"}}
        got = unpack(pack({}, joint_ranges=ranges)).joint_ranges
        assert got == {"measured_at": None, "source": None, "joint_roms": {"index_mcp": [0.0, 90.0]}}

    def test_the_source_is_cut_to_255_bytes(self):
        got = unpack(pack({}, joint_ranges=joint_ranges(source="r" * 400))).joint_ranges
        assert got["source"] == "r" * 255

    def test_a_reader_that_does_not_know_them_skips_them(self, monkeypatch):
        """0.14.0 and older skip section 16, and the layout version stays 1."""
        import orca_core.board_store as board_store

        doc = full_document()
        blob = pack(doc, joint_ranges=joint_ranges())
        assert LAYOUT_VERSION == 1 and blob[4] == 1
        monkeypatch.setattr(board_store, "_DECODED",
                            board_store._DECODED - {board_store.SEC_JOINT_RANGES})
        store = unpack(blob)
        assert store.calibration == doc
        assert store.joint_ranges is None

    @pytest.mark.parametrize("body", [
        b"",                                   # no measured_at length
        b"\x05ab",                             # measured_at runs past the section
        b"\x00\x00\x00\x01\x02",                 # 3 bytes of a 17-byte record
        b"\x00\x00" + struct.pack("<Bdd", 7, 0.0, 1.0),   # a joint never named
    ])
    def test_unreadable_ranges_drop_only_the_ranges(self, body, caplog, monkeypatch):
        import orca_core.board_store as board_store

        monkeypatch.setattr(board_store, "_unreadable_ranges_said", set())
        names = (2, 1, b"\x09index_mcp")
        travel = (5, 1, struct.pack("<Bd", 0, 131.5))
        store = unpack(_store(names, travel, (16, 1, body)))
        assert store.joint_ranges is None
        assert store.calibration["motor_travel_measured"] == {"index_mcp": 131.5}
        assert "joint ranges in this board store cannot be read" in caplog.text

    def test_with_the_joints_named_a_range_for_another_joint_is_left_out(self):
        """As the fingerprint section does, rather than refusing the pack."""
        store = unpack(pack({"motor_travel_measured": {"index_mcp": 1.0}},
                            joints=["index_mcp"],
                            joint_ranges=joint_ranges(joints=["index_mcp", "wrist"])))
        assert list(store.joint_ranges["joint_roms"]) == ["index_mcp"]

    def test_stripping_them_leaves_every_other_section_decoding_the_same(self):
        """What a reader that never knew section 16 sees: the same store."""
        doc = dict(full_document(), **tactile_document({"thumb": 2, "index": 3}))
        identity = BoardIdentity(side="left", hw_version=210, serial="ser-0000")
        blob = pack(doc, identity=identity, sequence=12, joint_ranges=joint_ranges())
        with_ranges, without = unpack(blob), unpack(_without_section(blob, 16))
        assert with_ranges.joint_ranges is not None and without.joint_ranges is None
        assert (with_ranges.calibration, with_ranges.identity, with_ranges.sequence) == \
            (without.calibration, without.identity, without.sequence)

    def test_seventeen_joints_cost_a_small_fraction_of_a_slot(self):
        without = _packed_size(full_document())
        cost = _packed_size(full_document(), joint_ranges=joint_ranges(source="s" * 255)) - without
        assert cost == 4 + 1 + len("2026-11-20T09:30:00Z") + 1 + 255 + 17 * 17
        assert cost < SLOT_BYTES * 0.05


class TestTheUnitStamps:
    """Section 17: per unit, when it was measured, when it was chosen, and how."""

    UNITS = {"motor": {"measured_at": "2026-11-10T08:00:00Z", "chosen_at": "2026-11-12T00:00:00Z",
                       "source": "restored"},
             "touch": {"measured_at": None, "chosen_at": None, "source": None},
             "ranges": {"measured_at": "2026-11-20T09:30:00Z", "chosen_at": "2026-11-20T09:30:00Z",
                        "source": "measured"}}

    def test_they_round_trip(self):
        store = unpack(pack(full_document(), joint_ranges=joint_ranges(), units=self.UNITS))
        assert store.units == self.UNITS

    def test_a_store_without_them_has_none_and_the_layout_stays_1(self):
        assert unpack(pack(full_document())).units is None
        assert pack(full_document(), units=self.UNITS)[4] == LAYOUT_VERSION == 1

    def test_a_reader_that_does_not_know_them_sees_the_same_store(self):
        """main 0.14 skips section 17: every other section decodes the same."""
        doc = dict(full_document(), **tactile_document({"thumb": 2}))
        blob = pack(doc, sequence=12, joint_ranges=joint_ranges(), units=self.UNITS)
        with_them, without = unpack(blob), unpack(_without_section(blob, 17))
        assert without.units is None
        assert (with_them.calibration, with_them.joint_ranges, with_them.sequence) == \
            (without.calibration, without.joint_ranges, without.sequence)

    def test_an_unknown_unit_is_skipped_and_unreadable_ones_drop_only_the_dates(self, caplog):
        unknown = struct.pack("<B", 9) + b"\x00\x00\x00" + struct.pack("<B", 1) + b"\x01a\x01b\x00"
        assert unpack(_store((17, 2, unknown))).units == {"motor": {"measured_at": "a", "chosen_at": "b",
                                                                     "source": None}}
        names = (2, 1, b"\x09index_mcp")
        travel = (5, 1, struct.pack("<Bd", 0, 131.5))
        store = unpack(_store(names, travel, (17, 1, b"\x01\x05ab")))
        assert store.units is None and store.calibration["motor_travel_measured"] == {"index_mcp": 131.5}
        assert "unit dates in this board store cannot be read" in caplog.text


class TestTheTactileSections:
    """A touch hand keeps its tactile calibration in the same document."""

    def test_they_round_trip_with_their_shape(self):
        doc = tactile_document()
        got = unpack(pack(doc, slot_bytes=1 << 20)).calibration
        counts = taxel_counts()
        for finger, n in counts.items():
            assert len(got["taxel_noise_gates"][finger]) == n
            assert len(got["sensor_offsets"][finger]) == n
            assert all(len(row) == 3 for row in got["sensor_offsets"][finger])
            assert len(got["resultant_offsets"][finger]) == 3

    def test_they_are_float32_which_the_sensor_scale_more_than_covers(self):
        """Each axis is reported on a single-byte scale, so 1/255 is its quantum."""
        doc = {"taxel_noise_gates": {"thumb": [0.1, 0.25, 1.0]}}
        got = unpack(pack(doc)).calibration["taxel_noise_gates"]["thumb"]
        for original, stored in zip([0.1, 0.25, 1.0], got):
            assert abs(original - stored) < 1e-6 * max(1.0, abs(original))
        assert got != [0.1, 0.25, 1.0]  # not exact, and that is the trade

    def test_a_hand_with_no_fingertips_stores_no_tactile_sections(self):
        got = unpack(pack(full_document())).calibration
        assert "taxel_noise_gates" not in got
        assert "sensor_offsets" not in got


class TestEveryShippedModelFits:
    """The per-model check.

    A hand with a different joint count, a different taxel count, or a new
    section fails here rather than on a board. Tactile is included for every
    model: fingertips can be added to a hand, and the slot is one size.
    """

    @pytest.mark.parametrize("config_path", sorted(
        str(p) for p in __import__("pathlib").Path("orca_core/models").rglob("config.yaml")
    ))
    def test_its_worst_case_fits_one_slot(self, config_path):
        config = load_config(config_path)
        motors = config.get("joint_to_motor_map") or {}
        joints = config.get("joint_ids") or list(motors)
        doc = full_document(joints=[str(j) for j in joints], motors=len(motors))
        doc.update(tactile_document())
        identity = BoardIdentity(side="right", hw_version=21, config=2500, serial="S" * 20)
        ranges = joint_ranges(joints=[str(j) for j in joints], source="s" * 255)
        size = _packed_size(doc, identity=identity, joint_ranges=ranges)
        assert size <= SLOT_BYTES, (
            f"{config_path}: worst case packs to {size} B, slot holds {SLOT_BYTES}"
        )
        # Room to grow: a slot should not be most of the way full already.
        assert size < SLOT_BYTES * 0.75, (
            f"{config_path}: {size} B is over three quarters of a {SLOT_BYTES} B slot; "
            "enlarge __cal_store_size in the firmware's linker script"
        )


def _without_section(blob, type_code):
    """``blob`` re-sealed without its sections of ``type_code``."""
    magic, version, count, flags, sequence, length, _ = struct.unpack_from("<4sBBHIHH", blob, 0)
    payload, kept, offset = blob[HEADER_BYTES:HEADER_BYTES + length], [], 0
    for _ in range(count):
        t, n, size = struct.unpack_from("<BBH", payload, offset)
        if t != type_code:
            kept.append(payload[offset:offset + 4 + size])
        offset += 4 + size
    body = b"".join(kept)
    header = struct.pack("<4sBBHIH", magic, version, len(kept), flags, sequence, len(body))
    return header + struct.pack("<H", crc16(header + body)) + body


def _store(*sections, sequence=1):
    """A CRC-valid store holding exactly ``sections`` (type, count, body)."""
    payload = b"".join(struct.pack("<BBH", t, n, len(body)) + body for t, n, body in sections)
    header = struct.pack("<4sBBHIH", MAGIC, LAYOUT_VERSION, len(sections), 0, sequence,
                         len(payload))
    return header + struct.pack("<H", crc16(header + payload)) + payload


class TestWhatItCannotHold:
    """A store that passes its CRC but whose sections are malformed, and a
    document the encoding cannot carry, are both a BoardStoreError: callers
    treat that as 'no store', never as a crash."""

    @pytest.mark.parametrize("section", [
        (4, 1, b"\x01\x00\x00\x00\x00"),          # motor limits: 5 bytes of a 17-byte record
        (1, 1, b"\x4c"),                          # identity cut short
        (14, 1, b"\x07"),                         # stamp cut short
        (11, 1, b"\x00\x05\x00\x00\x00"),         # taxel gates claiming 5 floats
    ])
    def test_a_short_section_behind_a_valid_crc(self, section):
        names = (10, 1, b"\x05thumb")
        with pytest.raises(BoardStoreError, match="does not hold"):
            unpack(_store(names, section))

    @pytest.mark.parametrize("doc, why", [
        ({"motor_travel_measured": {"índex_mcp": 1.0}}, "ASCII"),
        ({"motor_limits": {256: [0.0, 1.0]}}, "0-255"),
        ({"motor_travel_measured": {"j" * 300: 1.0}}, "255"),
        ({"motor_limits": {1: ["a", 1.0]}}, "cannot be packed"),
    ])
    def test_a_document_the_encoding_cannot_carry(self, doc, why):
        with pytest.raises(BoardStoreError, match=why):
            pack(doc)

    def test_a_hand_can_be_checked_before_its_run(self):
        from orca_core.board_store import check_packable

        check_packable(JOINTS, range(1, 18))
        with pytest.raises(BoardStoreError, match="0-255"):
            check_packable(JOINTS, [1, 300])
        with pytest.raises(BoardStoreError, match="ASCII"):
            check_packable(["dedo_índice"], [1])


class TestSectionsOfANewerWriter:
    """Types this version does not own (19 and up) are kept byte for byte, so the
    next push can carry them: writing the board never erases a newer writer's data."""

    PROVENANCE = (19, 3, b"run=r42;rig=pi;fit_px=0.31")
    QA = (23, 17, bytes(range(89)))
    RANGES = {"measured_at": "2026-11-20T09:30:00Z", "source": "rig",
              "joint_roms": {"index_mcp": [-12.5, 91.25]}}

    def _with(self, blob, *sections):
        """``blob`` with ``sections`` (type, count, body) appended, header and CRC fixed."""
        blob = bytearray(blob)
        payload = bytes(blob[HEADER_BYTES:]) + b"".join(
            struct.pack("<BBH", t, n, len(body)) + body for t, n, body in sections)
        blob[5] += len(sections)
        struct.pack_into("<H", blob, 12, len(payload))
        struct.pack_into("<H", blob, 14, crc16(bytes(blob[:14]) + payload))
        return bytes(blob[:HEADER_BYTES]) + payload

    @staticmethod
    def _raw_sections(blob):
        """Every section of ``blob`` as (type, count, body), in the order stored."""
        out, at = [], HEADER_BYTES
        for _ in range(blob[5]):
            t, n, length = struct.unpack_from("<BBH", blob, at)
            out.append((t, n, bytes(blob[at + 4:at + 4 + length])))
            at += 4 + length
        return out

    def test_they_are_read_as_they_are_stored_and_nothing_else_changes(self):
        from orca_core.board_store import RawSection

        plain = pack({"calibrated": True, "motor_limits": {1: [0.0, 1.0]}}, joint_ranges=self.RANGES)
        store = unpack(self._with(plain, self.PROVENANCE, self.QA))
        assert store.unknown_sections == (RawSection(*self.PROVENANCE), RawSection(*self.QA))
        bare = unpack(plain)
        assert bare.unknown_sections == ()
        assert (store.calibration, store.joint_ranges) == (bare.calibration, bare.joint_ranges)

    def test_packing_them_back_carries_every_byte(self):
        doc = {"calibrated": True, "motor_limits": {1: [0.0, 1.0]}}
        held = unpack(self._with(pack(doc, sequence=4), self.PROVENANCE, self.QA))
        again = pack({"calibrated": True, "motor_limits": {1: [0.0, 2.0]}}, sequence=5,
                     joint_ranges=self.RANGES, carry=held.unknown_sections)
        assert self._raw_sections(again)[-2:] == [self.PROVENANCE, self.QA]
        store = unpack(again)
        assert store.unknown_sections == held.unknown_sections
        assert store.calibration["motor_limits"] == {1: [0.0, 2.0]}
        assert store.joint_ranges == self.RANGES
        assert again[4] == LAYOUT_VERSION == 1, "the layout version never moves"

    def test_without_any_the_store_is_what_it_was(self):
        doc = {"calibrated": True, "motor_limits": {1: [0.0, 1.0]}}
        assert pack(doc, joint_ranges=self.RANGES, carry=()) == pack(doc, joint_ranges=self.RANGES)

    @pytest.mark.parametrize("owned", [1, 2, 16, 18])
    def test_a_type_built_here_is_never_carried(self, owned):
        from orca_core.board_store import RawSection

        with pytest.raises(BoardStoreError, match="built here"):
            pack({}, carry=[RawSection(owned, 1, b"\x00")])

    def test_what_does_not_fit_beside_them_is_refused_naming_them(self):
        from orca_core.board_store import RawSection, StoreFullError

        doc = {"calibrated": True, "motor_limits": {1: [0.0, 1.0]}}
        room = SLOT_BYTES - len(pack(doc)) - 4
        assert len(pack(doc, carry=[RawSection(40, 1, b"\x00" * room)])) == SLOT_BYTES
        with pytest.raises(StoreFullError) as caught:
            pack(doc, carry=[RawSection(40, 1, b"\x00" * (room + 1))])
        message = str(caught.value)
        assert "type 40 carried over unchanged" in message and "1 bytes more room" in message

    def test_at_most_255_sections_in_all(self):
        from orca_core.board_store import RawSection, StoreFullError

        with pytest.raises(StoreFullError, match="at most 255"):
            pack({}, carry=[RawSection(19, 0, b"")] * 255)
