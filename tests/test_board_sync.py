"""What a hand's own board keeps, and how it meets this computer's files.

The rule (orca_core.hand_units): per unit -- the motor calibration, the touch
zero, the joint ranges -- the version chosen later is in force, this
computer's or the board's; a tie goes to this computer. Nothing is copied from
the board: a version in force from it is applied from its store.
"""

import logging
import os
import sys
from datetime import datetime, timedelta, timezone

import pytest

import orca_core
from orca_core import (
    MockOrcaHand, OrcaHand, board_push, board_store, board_store_link, board_sync, hand_store,
)
from orca_core.board_store import BoardIdentity, pack
from orca_core.hardware.sensing.serial_discovery import OrcaBoardInfo
from orca_core.utils import read_yaml
from tests._helpers import copy_model_config

MODEL = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-right")
INFO = OrcaBoardInfo(role="motor", side="right", hw_version=210, serial="ser-0000",
                     board_id="0123456789ABCDEF")


class BoardedHand(MockOrcaHand):
    """Mock motors, but identity and board resolved exactly as a physical hand's are."""

    contact = board_sync.NO_BOARD
    _settle_identity = OrcaHand._settle_identity
    _settle_identity_at_construction = OrcaHand._settle_identity_at_construction

    def _contact_board(self, port):
        return type(self).contact


@pytest.fixture
def model_dir(tmp_path):
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(os.path.join(MODEL, "config.yaml"), folder / "config.yaml")
    return folder


@pytest.fixture
def connect(model_dir, monkeypatch):
    def connect(store=None):
        monkeypatch.setattr(BoardedHand, "contact", board_sync.BoardContact(info=INFO, store=store))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0]
        return hand
    return connect


@pytest.fixture
def config(model_dir):
    hand = OrcaHand(config_path=str(model_dir / "config.yaml"))
    hand.config = hand.config.with_hardware_version(210)
    return hand.config


def board_blob(config, *, calibrated_at="2026-11-10T08:00:00Z", sequence=3, limit=0.4,
               ratios=None, joint_ranges=None, units=None, zero=None):
    """What a board calibrated elsewhere holds for this hand (``units``: its section 17)."""
    from orca_core.calibration import joint_fingerprints

    limits = {m: [0.1, 0.1 + limit] for m in config.motor_ids}
    return pack({
        "calibrated": True, "wrist_calibrated": True,
        "motor_limits": limits,
        "joint_to_motor_ratios": ratios or {m: 99.0 for m in config.motor_ids},
        "sequence": sequence, "calibrated_at": calibrated_at,
        "fingerprint": joint_fingerprints(config), **(zero or {}),
    }, identity=BoardIdentity(side="right", hw_version=210, serial="ser-0000"), sequence=9,
        joint_ranges=joint_ranges, units=units)


@pytest.fixture
def at(monkeypatch):
    """Make "now" ``stamp`` for what this computer writes from here on."""
    def at(stamp):
        monkeypatch.setattr(hand_store, "now_iso", lambda: stamp)
        monkeypatch.setattr("orca_core.calibration_store.now_iso", lambda: stamp)
    return at


ZERO = {"sensor_offsets": {"thumb": [[1.0, 2.0, 3.0]]}, "resultant_offsets": {"thumb": [0.5, 0.5, 0.5]},
        "taxel_noise_gates": {"thumb": [0.25]}}


class TestFirstContact:
    def test_the_board_s_calibration_is_in_force_and_nothing_is_copied(self, connect, config):
        hand = connect(board_blob(config))
        assert not os.path.exists(hand.config.calibration_path), "nothing copied"
        info = hand.calibration_info
        assert (info["stored_on"], info["sequence"], info["calibrated_at"]) == ("board", 3, "2026-11-10T08:00:00Z")
        assert info["chosen_at"] == "2026-11-10T08:00:00Z", "a board without dates: chosen when measured"
        assert hand.calibrated
        units = hand.units_info
        assert units["motor"]["in_force"] == "board" and units["motor"]["computer"] is None
        assert units["ranges"]["in_force"] is None and units["touch"]["in_force"] is None

    def test_the_board_s_ratios_are_never_trusted(self, connect, config):
        hand = connect(board_blob(config))
        motor = hand.config.joint_to_motor_map["index_mcp"]
        lo, hi = hand.config.joint_roms_dict["index_mcp"]
        assert hand.joint_to_motor_ratios_dict[motor] == pytest.approx(0.4 / (hi - lo))

    def test_the_store_is_kept_beside_the_hand_s_files(self, connect, config):
        blob = board_blob(config)
        hand = connect(blob)
        assert (hand_store.hand_dir("ser-0000") / "board.bin").read_bytes() == blob

    def test_a_calibration_here_wins_and_keeps_the_board_s_as_the_one_to_go_back_to(self, connect, config):
        first = connect(board_blob(config))
        first.calibrate(persist=True)
        mine = dict(first.motor_limits_dict)
        info = first.calibration_info
        assert info["stored_on"] == "file" and info["previous"] == {"sequence": 3,
                                                                    "calibrated_at": "2026-11-10T08:00:00Z"}
        again = connect(board_blob(config, limit=0.9))
        assert again.motor_limits_dict == mine and again.units_info["motor"]["in_force"] == "computer"
        again.restore_previous_calibration()
        assert again.calibration_info["calibrated_at"] == "2026-11-10T08:00:00Z"
        assert again.units_info["motor"]["computer"]["how"] == "restored"

    def test_a_calibration_here_builds_on_the_board_s(self, connect, config):
        """Copied first: its ROM frame and encoder anchors stay when this calibration does not retake them."""
        from orca_core.calibration import joint_fingerprints
        units = {"motor": {"measured_at": "2026-11-10T08:00:00Z", "chosen_at": "2026-11-12T00:00:00Z",
                           "source": "restored"}}
        blob = pack({"calibrated": True, "motor_limits": {m: [0.1, 0.5] for m in config.motor_ids},
                     "sequence": 3, "calibrated_at": "2026-11-10T08:00:00Z", "rom_frame": "centered",
                     "joint_encoder_calibration": {"index_mcp": {"enc_at_anchor_count": 1234}},
                     "fingerprint": joint_fingerprints(config)},
                    identity=BoardIdentity(side="right", serial="ser-0000"), units=units)
        hand = connect(blob)
        hand.calibrate(persist=True)
        doc = read_yaml(hand.config.calibration_path)
        assert doc["rom_frame"] == "centered" and hand.rom_frame == "centered"
        assert doc["joint_encoder_calibration"] == {"index_mcp": {"enc_at_anchor_count": 1234}}
        assert doc["sequence"] == 4
        previous = read_yaml(os.path.join(hand.hand_dir, "calibration.previous.yaml"))
        assert previous["calibrated_at"] == "2026-11-10T08:00:00Z" and previous["chosen"]["at"] == \
            "2026-11-12T00:00:00Z", "the board's, with its dates, is the one to go back to"

    def test_a_board_unreadable_now_is_known_by_the_copy_last_read(self, connect, config, model_dir, monkeypatch):
        connect(board_blob(config, zero=ZERO))
        monkeypatch.setattr(BoardedHand, "contact", board_sync.BoardContact(info=INFO, store=None, store_unread=True))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0]
        units = hand.units_info
        assert units["motor"]["in_force"] == "board" and units["motor"]["board_source"] == "unreadable"
        assert hand.calibrated and hand.calibration_info["stored_on"] == "board"
        assert hand.touch_zero_in_force()["zero"] == ZERO

    def test_a_board_with_no_store_changes_nothing(self, connect):
        hand = connect(None)
        assert not os.path.exists(hand.config.calibration_path)
        assert hand.units_info["motor"]["in_force"] is None

    def test_a_store_this_version_cannot_read_is_not_used(self, connect, caplog):
        hand = connect(b"OHC1" + b"\x00" * 40)
        assert not os.path.exists(hand.config.calibration_path)
        assert "cannot be read" in caplog.text

    def test_a_store_with_a_valid_crc_but_a_short_section_is_not_used(self, connect, caplog):
        from tests.test_board_store import _store

        hand = connect(_store((4, 1, b"\x01\x00\x00")))
        assert hand.is_connected()
        assert hand.calibration_info["stored_on"] is None
        assert not os.path.exists(hand.config.calibration_path)
        assert "cannot be read" in caplog.text


class TestNewestChosenWins:
    def computer_calibrated(self, connect, config, at, when="2026-11-15T00:00:00Z"):
        hand = connect(board_blob(config, calibrated_at="2026-11-01T00:00:00Z"))
        at(when)
        hand.calibrate(persist=True)          # the computer's, measured and chosen at `when`
        return hand

    def test_a_board_calibration_chosen_later_is_in_force_with_both_versions_said(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        motor = hand.config.motor_ids[0]
        assert hand.motor_limits_dict[motor] == pytest.approx([0.1, 1.0])
        u = hand.units_info["motor"]
        assert u["in_force"] == "board"
        assert u["board"] == {"measured_at": "2026-11-20T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                              "how": None}
        assert u["computer"] == {"measured_at": "2026-11-15T00:00:00Z", "chosen_at": "2026-11-15T00:00:00Z",
                                 "how": "measured"}
        assert hand.calibration_info["calibrated_at"] == "2026-11-20T00:00:00Z"
        assert read_yaml(hand.config.calibration_path)["calibrated_at"] == "2026-11-15T00:00:00Z", "not copied"

    def test_an_older_board_calibration_is_not(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-02T00:00:00Z", limit=0.9))
        assert hand.units_info["motor"]["in_force"] == "computer"

    def test_a_tie_goes_to_this_computer(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-15T00:00:00Z", limit=0.9))
        assert hand.units_info["motor"]["in_force"] == "computer"

    def test_the_board_s_dates_say_when_it_was_chosen(self, connect, config, at):
        """Section 17: a board calibration measured before this computer's but chosen after it wins."""
        self.computer_calibrated(connect, config, at)
        units = {"motor": {"measured_at": "2026-11-02T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                           "source": "restored"}}
        hand = connect(board_blob(config, calibrated_at="2026-11-02T00:00:00Z", limit=0.9, units=units))
        assert hand.units_info["motor"]["in_force"] == "board"
        assert hand.units_info["motor"]["board"]["how"] == "restored"
        stale = {"motor": {**units["motor"], "measured_at": "2026-10-01T00:00:00Z"}}
        hand = connect(board_blob(config, calibrated_at="2026-11-02T00:00:00Z", limit=0.9, units=stale))
        assert hand.units_info["motor"]["in_force"] == "computer", "dates of another calibration: not believed"

    def test_a_date_in_the_future_is_not_believed(self, connect, config, at, caplog):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2099-01-01T00:00:00Z", limit=0.9))
        u = hand.units_info["motor"]
        assert u["in_force"] == "computer" and u["board"]["chosen_at"] is None
        assert "ahead of this computer's clock" in caplog.text

    def test_it_never_talks_to_the_board(self, connect, config, at, monkeypatch):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        import serial

        monkeypatch.setattr(serial, "Serial", lambda *a, **k: pytest.fail("opened a port"))
        monkeypatch.setattr(board_sync, "contact_board", lambda *a, **k: pytest.fail("asked"))
        assert hand.units_info["motor"]["in_force"] == "board"
        assert hand.touch_zero_in_force()["in_force"] is None

    def test_keeping_this_computer_s_chooses_it_now(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        at("2026-11-21T00:00:00Z")
        units = hand.choose_version("motor", "computer")
        assert units["motor"]["in_force"] == "computer"
        assert units["motor"]["computer"] == {"measured_at": "2026-11-15T00:00:00Z",
                                              "chosen_at": "2026-11-21T00:00:00Z", "how": "kept over the board's"}
        again = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        assert again.units_info["motor"]["in_force"] == "computer", "it sticks"

    def test_using_the_board_s_chooses_it_without_copying_it(self, connect, config, at):
        hand = self.computer_calibrated(connect, config, at, when="2026-11-25T00:00:00Z")
        blob = board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9)
        hand = connect(blob)
        assert hand.units_info["motor"]["in_force"] == "computer"
        units = hand.choose_version("motor", "board")
        assert units["motor"]["in_force"] == "board" and units["motor"]["board"]["how"] == "chosen from the board"
        assert read_yaml(hand.config.calibration_path)["calibrated_at"] == "2026-11-25T00:00:00Z", "not copied"
        assert connect(blob).units_info["motor"]["in_force"] == "board", "it sticks"
        other = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.7))
        assert other.units_info["motor"]["in_force"] == "computer", "chosen for that version only"

    def test_this_computer_s_beats_a_board_dated_ahead_even_within_a_second(self, connect, config, at):
        ahead = (datetime.now(timezone.utc) + timedelta(hours=3)).isoformat(timespec="seconds").replace("+00:00", "Z")
        units = {"motor": {"measured_at": "2026-11-10T08:00:00Z", "chosen_at": ahead, "source": "restored"}}
        blob = board_blob(config, units=units)
        hand = connect(blob)
        hand.calibrate(persist=True)
        assert connect(blob).units_info["motor"]["in_force"] == "computer", "a fresh calibration wins"
        hand = connect(blob)
        hand.choose_version("motor", "board")
        hand = connect(blob)
        board_at = hand.units_info["motor"]["board"]["chosen_at"]
        at(board_at)                                        # the same second as the board's choice
        hand.choose_version("motor", "computer")
        again = connect(blob)
        assert again.units_info["motor"]["in_force"] == "computer"
        assert again.units_info["motor"]["computer"]["chosen_at"] > board_at

    def test_a_change_to_the_board_s_copy_beats_a_board_dated_ahead(self, connect, config):
        ahead = (datetime.now(timezone.utc) + timedelta(hours=3)).isoformat(timespec="seconds").replace("+00:00", "Z")
        blob = board_blob(config, units={"motor": {"measured_at": "2026-11-10T08:00:00Z", "chosen_at": ahead,
                                                   "source": "restored"}})
        connect(blob).set_rom_frame("centered", persist=True)
        again = connect(blob)
        assert again.units_info["motor"]["in_force"] == "computer" and again.rom_frame == "centered"

    def test_using_the_board_s_with_nothing_on_it_is_refused(self, connect):
        with pytest.raises(RuntimeError, match="held no motor calibration"):
            connect(None).choose_version("motor", "board")

    def test_0_14_s_board_calibration_methods_map_onto_the_units(self, connect, config, at):
        """orca_ui main (orca-core>=0.14,<0.15) still calls board_calibration_newer,
        keep_computer_calibration and adopt_board_calibration: deprecated, never removed under it."""
        self.computer_calibrated(connect, config, at)
        blob = board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9)
        hand = connect(blob)
        with pytest.deprecated_call():
            newer = hand.board_calibration_newer()
        assert newer["board"]["calibrated_at"] == "2026-11-20T00:00:00Z"
        assert newer["computer"]["calibrated_at"] == "2026-11-15T00:00:00Z"
        at("2026-11-21T00:00:00Z")
        with pytest.deprecated_call():
            assert hand.keep_computer_calibration() == newer
        assert hand.units_info["motor"]["in_force"] == "computer"
        with pytest.deprecated_call():
            assert hand.board_calibration_newer() is None and hand.keep_computer_calibration() is None
        with pytest.deprecated_call():
            info = hand.adopt_board_calibration()
        assert info["path"] == hand.config.calibration_path and info["stored_on"] == "board"
        with pytest.deprecated_call():
            assert hand.board_calibration_newer() is None, "chosen here: nothing left to offer"
        assert connect(blob).units_info["motor"]["in_force"] == "board"
        with pytest.raises(RuntimeError, match="held no motor calibration"), pytest.deprecated_call():
            connect(None).adopt_board_calibration()

    def test_changing_the_board_s_calibration_keeps_a_copy_here(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        hand = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        hand.set_rom_frame("centered", persist=True)
        doc = read_yaml(hand.config.calibration_path)
        assert doc["calibrated_at"] == "2026-11-20T00:00:00Z" and doc["rom_frame"] == "centered"
        assert doc["chosen"]["how"] == "changed from the board's"
        assert hand.calibration_info["previous"]["calibrated_at"] == "2026-11-15T00:00:00Z"
        assert hand.units_info["motor"]["in_force"] == "computer"

    def test_undo_chooses_the_one_it_brings_back(self, connect, config, at):
        self.computer_calibrated(connect, config, at)
        at("2026-11-16T00:00:00Z")
        connect(None).calibrate(persist=True)
        at("2026-11-21T00:00:00Z")
        hand = connect(board_blob(config, calibrated_at="2026-11-20T00:00:00Z", limit=0.9))
        assert hand.units_info["motor"]["in_force"] == "board"
        hand.restore_previous_calibration()
        u = hand.units_info["motor"]
        assert u["in_force"] == "computer"
        assert u["computer"] == {"measured_at": "2026-11-15T00:00:00Z", "chosen_at": "2026-11-21T00:00:00Z",
                                 "how": "restored"}

    def test_a_file_an_older_orca_core_rewrote_is_chosen_when_it_was_measured(self, connect, config, at):
        hand = self.computer_calibrated(connect, config, at)
        doc = read_yaml(hand.config.calibration_path)
        doc["calibrated_at"] = "2026-11-18T00:00:00Z"   # main 0.14 recalibrated, keeping our mark
        hand_store.write_doc(hand.config.calibration_path, doc)
        hand = connect(None)
        assert hand.units_info["motor"]["computer"]["chosen_at"] == "2026-11-18T00:00:00Z"


class TestTheTouchZero:
    def test_the_board_s_zero_is_in_force_with_none_here(self, connect, config):
        hand = connect(board_blob(config, zero=ZERO))
        zero = hand.touch_zero_in_force()
        assert zero["in_force"] == "board" and zero["zero"] == ZERO
        assert hand.units_info["touch"]["board"] == {"measured_at": None, "chosen_at": None, "how": None}
        assert not os.path.exists(os.path.join(hand.hand_dir, "touch_zero.yaml")), "nothing copied"

    def test_a_zero_here_wins_over_the_board_s_undated_one(self, connect, config):
        from orca_core import hand_units
        hand = connect(board_blob(config, zero=ZERO))
        mine = {"sensor_offsets": {"thumb": [[0.0, 0.0, 9.0]]}}
        hand.keep_touch_zero(mine)
        assert hand.touch_zero_in_force() == {"zero": mine, "in_force": "computer",
                                              "path": os.path.join(hand.hand_dir, "touch_zero.yaml")}
        hand.keep_touch_zero(None)
        cleared = hand.touch_zero_in_force()
        assert cleared["in_force"] == "computer" and cleared["zero"] == {}, "a cleared zero is a choice too"
        previous = read_yaml(os.path.join(hand.hand_dir, "touch_zero.previous.yaml"))
        assert previous["sensor_offsets"] == mine["sensor_offsets"], "the zero it replaced is kept"

    def test_a_board_zero_chosen_later_wins(self, connect, config, at):
        from orca_core import hand_units
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        hand_units.write_touch_zero(str(folder / "calibration.yaml"), {"sensor_offsets": {"thumb": [[9.0, 9.0, 9.0]]}})
        units = {"touch": {"measured_at": "2026-11-20T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                           "source": "measured"}}
        hand = connect(board_blob(config, zero=ZERO, units=units))
        assert hand.touch_zero_in_force()["zero"] == ZERO

    def test_an_old_calibration_s_touch_keys_are_an_undated_zero_moved_out_on_the_next_write(
            self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        hand_store.write_doc(folder / "calibration.yaml", {"sensor_offsets": ZERO["sensor_offsets"]})
        hand = connect(None)
        assert hand.touch_zero_in_force()["zero"] == {"sensor_offsets": ZERO["sensor_offsets"]}
        assert hand.units_info["touch"]["computer"] == {"measured_at": None, "chosen_at": None, "how": None}
        hand.calibrate(persist=True)
        assert read_yaml(folder / "touch_zero.yaml")["sensor_offsets"] == ZERO["sensor_offsets"]
        assert read_yaml(folder / "touch_zero.yaml")["measured_at"] is None, "still undated"
        assert hand.touch_zero_in_force()["zero"] == {"sensor_offsets": ZERO["sensor_offsets"]}
        doc = read_yaml(folder / "calibration.yaml")
        assert doc["sensor_offsets"] == ZERO["sensor_offsets"] and "touch_zero_mirror" in doc, \
            "kept there as the mirror an older orca_core reads"

    def test_an_undated_zero_loses_to_a_dated_one_on_the_board(self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        hand_store.write_doc(folder / "calibration.yaml", {"sensor_offsets": {"thumb": [[7.0, 7.0, 7.0]]}})
        units = {"touch": {"measured_at": "2026-11-20T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                           "source": "measured"}}
        hand = connect(board_blob(config, zero=ZERO, units=units))
        assert hand.touch_zero_in_force()["in_force"] == "board"
        hand.choose_version("touch", "computer")
        assert hand.touch_zero_in_force()["zero"] == {"sensor_offsets": {"thumb": [[7.0, 7.0, 7.0]]}}
        mine = hand.units_info["touch"]["computer"]
        assert mine["measured_at"] is None and mine["chosen_at"], "chosen now, still undated"

    def test_the_zero_in_force_is_mirrored_into_calibration_yaml_for_an_older_orca_core(self, connect, config):
        units = {"touch": {"measured_at": "2026-11-20T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                           "source": "measured"}}
        hand = connect(board_blob(config, zero=ZERO, units=units))
        hand.calibrate(persist=True)
        doc = read_yaml(hand.config.calibration_path)
        assert {k: doc[k] for k in ZERO} == ZERO, "the board's, in force: main pushes it back"
        mine = {"sensor_offsets": {"thumb": [[0.0, 0.0, 9.0]]}}
        hand.keep_touch_zero(mine)
        doc = read_yaml(hand.config.calibration_path)
        assert doc["sensor_offsets"] == mine["sensor_offsets"] and "resultant_offsets" not in doc
        assert connect(board_blob(config, zero=ZERO, units=units)).touch_zero_in_force()["zero"] == mine, \
            "the mirror is no zero of its own"

    def test_a_zero_an_older_orca_core_wrote_after_the_move_is_dated_by_the_file(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        hand = connect(None)
        hand.calibrate(persist=True)
        at("2026-11-15T00:00:00Z")
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        path = folder / "calibration.yaml"
        doc = read_yaml(path)
        doc["sensor_offsets"] = {"thumb": [[5.0, 5.0, 5.0]]}           # main 0.14 zeroes the hand
        hand_store.write_doc(path, doc)
        hand = connect(None)
        assert hand.touch_zero_in_force()["zero"] == {"sensor_offsets": {"thumb": [[5.0, 5.0, 5.0]]}}
        assert hand.units_info["touch"]["computer"]["how"] == "written by an older orca_core"
        hand.calibrate(persist=True)                                  # a write settles it, nothing dropped
        assert read_yaml(folder / "touch_zero.yaml")["sensor_offsets"] == {"thumb": [[5.0, 5.0, 5.0]]}
        assert read_yaml(folder / "touch_zero.previous.yaml")["sensor_offsets"] == {"thumb": [[1.0, 1.0, 1.0]]}

    def test_an_older_orca_core_s_zero_that_loses_is_kept_as_the_previous(self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        path = folder / "calibration.yaml"
        doc = read_yaml(path)
        del doc["sensor_offsets"]                                     # main 0.14's Reset Zero, long ago
        hand_store.write_doc(path, doc)
        old = datetime(2026, 11, 1).timestamp()
        os.utime(path, (old, old))
        hand = connect(None)
        assert hand.touch_zero_in_force()["zero"] == {"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}}
        hand.calibrate(persist=True)
        previous = read_yaml(folder / "touch_zero.previous.yaml")
        assert "sensor_offsets" not in previous and previous["chosen"]["how"] == "written by an older orca_core"

    OLD14 = {"thumb": [[5.0, 5.0, 5.0]]}
    BOARD_TOUCH = {"touch": {"measured_at": "2026-11-20T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z",
                             "source": "measured"}}

    def _zeroed_by_0_14(self, folder, zero=OLD14):
        path = folder / "calibration.yaml"
        doc = {k: v for k, v in read_yaml(path).items() if k not in ZERO}   # 0.14 replaces the zero whole
        if zero is not None:
            doc["sensor_offsets"] = zero                                     # (None: its Reset Zero)
        hand_store.write_doc(path, doc)

    def test_choosing_the_board_s_zero_keeps_a_zero_0_14_wrote(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        self._zeroed_by_0_14(folder)
        hand = connect(board_blob(config, zero=ZERO, units=self.BOARD_TOUCH))
        hand.choose_version("touch", "board")
        kept = [read_yaml(folder / f).get("sensor_offsets") for f in ("touch_zero.yaml", "touch_zero.previous.yaml")]
        assert self.OLD14 in kept, "0.14's zero is kept, never written over by the mirror"

    def test_a_zero_0_14_wrote_on_a_computer_with_only_the_mirror_wins(self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        blob = board_blob(config, zero=ZERO, units=self.BOARD_TOUCH)
        connect(blob).set_rom_frame("centered", persist=True)      # the board's zero mirrored, no touch_zero.yaml
        assert not (folder / "touch_zero.yaml").exists()
        self._zeroed_by_0_14(folder)
        assert connect(blob).touch_zero_in_force()["zero"] == {"sensor_offsets": self.OLD14}

    def test_a_reset_zero_by_0_14_is_new_even_when_it_equals_a_cleared_one_here(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero(None)
        blob = board_blob(config, zero=ZERO, units=self.BOARD_TOUCH)
        connect(blob).set_rom_frame("centered", persist=True)      # the mirror holds the board's zero
        self._zeroed_by_0_14(folder, None)
        assert connect(blob).touch_zero_in_force()["zero"] == {}, "0.14's Reset Zero is the newest"

    def test_0_14_rewriting_the_file_keeps_the_mirror_a_mirror(self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        blob = board_blob(config, zero=ZERO, units=self.BOARD_TOUCH)
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        connect(blob).choose_version("touch", "board")
        path = folder / "calibration.yaml"
        doc = read_yaml(path)
        doc["rom_frame"] = "centered"                               # 0.14 rewrites, keeping unknown keys
        hand_store.write_doc(path, doc)
        future = datetime.now().timestamp() + 3600
        os.utime(path, (future, future))
        assert connect(blob).units_info["touch"]["computer"]["how"] != "written by an older orca_core"

    def test_a_zero_0_14_wrote_is_moved_out_at_connect_and_keeps_its_date(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        self._zeroed_by_0_14(folder)
        first = connect(None).units_info["touch"]["computer"]
        assert first["how"] == "written by an older orca_core"
        assert read_yaml(folder / "touch_zero.yaml")["sensor_offsets"] == self.OLD14, "moved out at connect"
        assert read_yaml(folder / "touch_zero.previous.yaml")["sensor_offsets"] == {"thumb": [[1.0, 1.0, 1.0]]}
        later = datetime.now().timestamp() + 3600
        os.utime(folder / "calibration.yaml", (later, later))
        assert connect(None).units_info["touch"]["computer"]["chosen_at"] == first["chosen_at"], \
            "its date no longer moves with the file's"

    def _previous_kept(self, connect, at, folder):
        at("2026-11-15T00:00:00Z")
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[0.0, 0.0, 0.0]]}})
        at("2026-11-16T00:00:00Z")
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})

    def test_settling_twice_never_loses_the_previous_zero(self, connect, config, at, monkeypatch):
        """A failure between the two writes of a move, then a retry: the zero it replaced stays."""
        from orca_core import hand_units
        folder = hand_store.open_hand_folder("ser-0000")[0]
        self._previous_kept(connect, at, folder)
        self._zeroed_by_0_14(folder)
        real = hand_units._accounted_for
        monkeypatch.setattr(hand_units, "_accounted_for", lambda p: (_ for _ in ()).throw(OSError("disk full")))
        assert connect(None).touch_zero_in_force()["zero"] == {"sensor_offsets": self.OLD14}, \
            "the connect survives, the keys win by the file's date"
        monkeypatch.setattr(hand_units, "_accounted_for", real)
        connect(None)
        assert read_yaml(folder / "touch_zero.yaml")["sensor_offsets"] == self.OLD14
        assert read_yaml(folder / "touch_zero.previous.yaml")["sensor_offsets"] == {"thumb": [[1.0, 1.0, 1.0]]}

    def test_nothing_is_settled_in_a_newer_orca_core_s_file(self, connect, config, at):
        from orca_core.utils.utils import write_yaml_atomic
        folder = hand_store.open_hand_folder("ser-0000")[0]
        self._previous_kept(connect, at, folder)
        path = folder / "calibration.yaml"
        write_yaml_atomic(str(path), {**read_yaml(path), "sensor_offsets": self.OLD14, "schema": 99})
        for _ in range(2):
            connect(None)
        assert read_yaml(folder / "touch_zero.yaml")["sensor_offsets"] == {"thumb": [[1.0, 1.0, 1.0]]}
        assert read_yaml(folder / "touch_zero.previous.yaml")["sensor_offsets"] == {"thumb": [[0.0, 0.0, 0.0]]}

    def test_a_reset_zero_equal_to_a_cleared_one_keeps_the_previous(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        hand = connect(None)
        hand.calibrate(persist=True)
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[1.0, 1.0, 1.0]]}})
        hand.keep_touch_zero(None)
        blob = board_blob(config, zero=ZERO, units=self.BOARD_TOUCH)
        connect(blob).set_rom_frame("centered", persist=True)
        self._zeroed_by_0_14(folder, None)
        assert connect(blob).touch_zero_in_force()["zero"] == {}
        assert read_yaml(folder / "touch_zero.previous.yaml")["sensor_offsets"] == {"thumb": [[1.0, 1.0, 1.0]]}

    def test_a_connect_survives_a_zero_that_cannot_be_moved_out(self, connect, config, at, monkeypatch):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        self._previous_kept(connect, at, folder)
        self._zeroed_by_0_14(folder)
        real = hand_store.write_doc

        def read_only(path, doc):
            if "touch_zero" in str(path):
                raise PermissionError("read-only")
            return real(path, doc)
        monkeypatch.setattr(hand_store, "write_doc", read_only)
        assert connect(None).touch_zero_in_force()["zero"] == {"sensor_offsets": self.OLD14}

    def test_numpy_values_mirror_like_plain_ones(self):
        import numpy as np
        from orca_core import hand_units
        assert hand_units.digest({"t": [np.float64(1.5), np.float32(2.0)]}) == hand_units.digest({"t": [1.5, 2.0]})

    def test_a_cleared_zero_travels_through_the_board(self, connect, config, at):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        at("2026-11-15T00:00:00Z")
        from orca_core import hand_units
        hand_units.write_touch_zero(str(folder / "calibration.yaml"), ZERO)
        cleared = {"touch": {"measured_at": None, "chosen_at": "2026-11-20T00:00:00Z", "source": "cleared"}}
        hand = connect(board_blob(config, units=cleared))
        assert hand.touch_zero_in_force() == {"zero": {}, "in_force": "board",
                                              "path": str(folder / "touch_zero.yaml")}

    def test_a_zero_here_beats_a_board_zero_dated_ahead(self, connect, config):
        ahead = (datetime.now(timezone.utc) + timedelta(hours=3)).isoformat(timespec="seconds")
        units = {"touch": {"measured_at": ahead, "chosen_at": ahead, "source": "measured"}}
        hand = connect(board_blob(config, zero=ZERO, units=units))
        hand.keep_touch_zero({"sensor_offsets": {"thumb": [[0.0, 0.0, 1.0]]}})
        assert hand.touch_zero_in_force()["in_force"] == "computer"


BOARD_RANGES = {"measured_at": "2026-11-20T09:30:00Z", "source": "camera rig, run2",
                "joint_roms": {"index_mcp": [-12.5, 91.25], "wrist": [-40.0, 30.0]}}


class TestTheBoardsJointRanges:
    """Ranges measured on the hand that its board holds are in force while this
    computer has no joint_ranges.yaml for it, and are never written to one."""

    def test_they_are_in_force_and_said_to_come_from_the_board(self, connect, config):
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand.config.joint_roms_dict["wrist"] == [-40.0, 30.0]
        assert hand.joint_ranges_info == {"source": "measured", "measured_at": "2026-11-20T09:30:00Z",
                                          "chosen_at": "2026-11-20T09:30:00Z",
                                          "joints": ["index_mcp", "wrist"],
                                          "stored_on": "board", "path": None}

    def test_they_are_not_copied_into_a_file(self, connect, config):
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        assert not os.path.exists(os.path.join(hand.hand_dir, "joint_ranges.yaml"))
        assert "joint_ranges" not in read_yaml(hand.config.calibration_path)

    def test_the_ratio_is_fitted_to_them(self, connect, config):
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        motor = hand.config.joint_to_motor_map["index_mcp"]
        assert hand.joint_to_motor_ratios_dict[motor] == pytest.approx(0.4 / (91.25 + 12.5))

    def test_the_file_chosen_later_wins(self, connect, config):
        hand_store.write_joint_ranges(
            hand_store.open_hand_folder("ser-0000")[0], {"index_pip": [0.0, 95.0]},
            source="camera rig", measured_at="2026-11-21T00:00:00Z", joint_ids=config.joint_ids)
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        model = config.joint_roms_dict["index_mcp"]
        assert hand.config.joint_roms_dict["index_pip"] == [0.0, 95.0]
        assert hand.config.joint_roms_dict["index_mcp"] == model
        assert hand.joint_ranges_info == {
            "source": "measured", "measured_at": "2026-11-21T00:00:00Z", "chosen_at": "2026-11-21T00:00:00Z",
            "joints": ["index_pip"], "stored_on": "file", "path": os.path.join(hand.hand_dir, "joint_ranges.yaml")}

    def test_the_board_s_chosen_later_win_and_a_tie_goes_to_the_file(self, connect, config):
        folder = hand_store.open_hand_folder("ser-0000")[0]
        for measured_at, stored_on in (("2026-11-19T00:00:00Z", "board"), ("2026-11-20T09:30:00Z", "file")):
            hand_store.write_joint_ranges(folder, {"index_pip": [0.0, 95.0]}, source="camera rig",
                                          measured_at=measured_at, joint_ids=config.joint_ids)
            hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
            assert hand.joint_ranges_info["stored_on"] == stored_on
        hand.choose_version("ranges", "board")
        assert connect(board_blob(config, joint_ranges=BOARD_RANGES)).joint_ranges_info["stored_on"] == "board"
        assert os.path.exists(folder / "joint_ranges.yaml"), "the file is kept, only not in force"

    def test_a_file_with_no_range_to_apply_leaves_the_board_s_in_force(self, connect, config):
        hand_store.write_doc(hand_store.open_hand_folder("ser-0000")[0] / "joint_ranges.yaml",
                             {"joint_roms": {"index_pip": [5.0, 1.0], "not_a_joint": [0, 1]}})
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand.joint_ranges_info["stored_on"] == "board"

    def test_a_board_without_them_leaves_the_model_s(self, connect, config):
        hand = connect(board_blob(config))
        assert hand.joint_ranges_info["source"] == "model"
        assert hand.config.joint_roms_dict["index_mcp"] == config.joint_roms_dict["index_mcp"]

    def test_a_board_that_no_longer_holds_them_takes_them_out_of_force(self, connect, config):
        connect(board_blob(config, joint_ranges=BOARD_RANGES))
        hand = connect(board_blob(config))
        assert hand.joint_ranges_info["source"] == "model"
        assert hand.config.joint_roms_dict["index_mcp"] == config.joint_roms_dict["index_mcp"]

    def test_a_range_this_hand_cannot_apply_is_ignored(self, connect, config, caplog):
        odd = {"measured_at": None, "source": None,
               "joint_roms": {"index_mcp": [-12.5, 91.25], "index_pip": [5.0, 1.0],
                              "not_a_joint": [0.0, 1.0]}}
        with caplog.at_level(logging.DEBUG, logger="orca_core.hand_store"):
            hand = connect(board_blob(config, joint_ranges=odd))
        assert hand.joint_ranges_info["joints"] == ["index_mcp"]
        said = {r.getMessage().split("=")[0]: r.levelno for r in caplog.records
                if r.getMessage().startswith("ignoring joint range")}
        assert said == {"ignoring joint range index_pip": logging.WARNING,
                        "ignoring joint range not_a_joint": logging.DEBUG}

    def test_a_hardware_version_change_keeps_them(self, connect, config):
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        hand.set_hardware_version(211)
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand.joint_ranges_info["stored_on"] == "board"

    def test_a_store_that_could_not_be_read_now_keeps_the_last_read_copy_s(
            self, connect, config, model_dir, monkeypatch):
        connect(board_blob(config, joint_ranges=BOARD_RANGES))
        monkeypatch.setattr(BoardedHand, "contact",
                            board_sync.BoardContact(info=INFO, store_unread=True))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0]
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand.joint_ranges_info["stored_on"] == "board"

    def test_a_store_this_version_cannot_decode_keeps_the_last_read_copy_s(self, connect, config):
        connect(board_blob(config, joint_ranges=BOARD_RANGES))
        hand = connect(b"OHC1" + b"\x00" * 40)
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]

    def test_a_board_that_says_it_holds_no_store_has_no_ranges(self, connect, config):
        connect(board_blob(config, joint_ranges=BOARD_RANGES))
        hand = connect(None)
        assert hand.joint_ranges_info["source"] == "model"

    def test_a_stored_hand_takes_them_from_the_store_last_read(self, connect, config, model_dir):
        connect(board_blob(config, joint_ranges=BOARD_RANGES))
        hand = OrcaHand(config_path=str(model_dir / "config.yaml"))
        hand._use_stored_hand("ser-0000")
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand.joint_ranges_info["stored_on"] == "board"
        assert hand._board_store.joint_ranges == BOARD_RANGES, "store and ranges agree"

    def test_a_hand_whose_board_was_asked_keeps_what_it_said(self, connect, config):
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        (hand_store.hand_dir("ser-0000") / "board.bin").write_bytes(board_blob(config))
        hand._use_stored_hand("ser-0000")
        assert hand.config.joint_roms_dict["index_mcp"] == [-12.5, 91.25]
        assert hand._board_store.joint_ranges == BOARD_RANGES

    def test_what_the_board_held_is_known_without_asking_it_again(self, connect, config,
                                                                 monkeypatch):
        """board_joint_ranges answers from the store read at connect, never from the port the
        connected hand holds; a board that said it holds nothing is known to hold none."""
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        monkeypatch.setattr(board_sync, "contact_board", lambda *a, **k: pytest.fail("asked the board"))
        monkeypatch.setattr(board_push, "board_contents", lambda *a, **k: pytest.fail("asked the board"))
        assert hand.board_store_known and hand.board_joint_ranges == BOARD_RANGES
        hand.board_joint_ranges["joint_roms"].clear()
        assert hand.board_joint_ranges == BOARD_RANGES, "a copy"
        empty = connect(None)
        assert empty.board_store_known and empty.board_joint_ranges is None
        assert connect(board_blob(config)).board_joint_ranges is None

    def test_the_board_s_firmware_version_is_what_it_reported_at_connect(self, model_dir,
                                                                         monkeypatch):
        import dataclasses

        monkeypatch.setattr(BoardedHand, "contact", board_sync.BoardContact(
            info=dataclasses.replace(INFO, fw_version=4)))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0] and hand.board_firmware_version == 4
        monkeypatch.setattr(BoardedHand, "contact", board_sync.NO_BOARD)
        plain = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert plain.connect()[0] and plain.board_firmware_version is None
        assert MockOrcaHand(config_path=str(model_dir / "config.yaml")).board_firmware_version is None

    def test_a_hand_without_a_board_knows_nothing_of_one(self, model_dir):
        hand = MockOrcaHand(config_path=str(model_dir / "config.yaml"))
        assert not hand.board_store_known and hand.board_joint_ranges is None
        assert hand.board_store_source is None

    def test_where_what_the_board_held_comes_from_is_said(self, connect, config, model_dir,
                                                          monkeypatch):
        """Read at this connect; the copy last read (board.bin, its date) for a hand not asked; a
        store that could not be read at connect, its ranges the copy's when there is one."""
        hand = connect(board_blob(config, joint_ranges=BOARD_RANGES))
        assert hand.board_store_source == {"source": "connect", "copy_from": None}
        assert connect(None).board_store_source == {"source": "connect", "copy_from": None}, \
            "a board that said it holds nothing"

        stored = OrcaHand(config_path=str(model_dir / "config.yaml"))
        stored._use_stored_hand("ser-0000")
        copy = stored.board_store_source
        assert copy["source"] == "copy" and stored.board_joint_ranges == BOARD_RANGES
        cache = hand_store.hand_dir("ser-0000") / "board.bin"
        assert datetime.fromisoformat(copy["copy_from"]).timestamp() == int(cache.stat().st_mtime)

        monkeypatch.setattr(BoardedHand, "contact",
                            board_sync.BoardContact(info=INFO, store_unread=True))
        unread = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert unread.connect()[0]
        assert unread.board_store_source == {"source": "unreadable", "copy_from": copy["copy_from"]}
        assert unread.board_store_known and unread.board_joint_ranges == BOARD_RANGES, "the copy's"

        cache.unlink()
        undecodable = connect(b"OHC1" + b"\x00" * 40)
        assert undecodable.board_store_source == {"source": "unreadable", "copy_from": None}
        assert undecodable.board_joint_ranges is None

    def test_a_mock_hand_drops_what_a_board_held(self, model_dir):
        hand = MockOrcaHand(config_path=str(model_dir / "config.yaml"))
        hand._board_store = board_store.unpack(board_blob(hand.config, joint_ranges=BOARD_RANGES))
        hand._settle_identity(board_sync.NO_BOARD)
        assert hand._board_store is None and hand.board_joint_ranges is None
        assert hand.joint_ranges_info["source"] == "model"


class TestReadingTheBoardAtConnect:
    """An unchanged store costs one question, not a full read."""

    @pytest.fixture
    def port(self, monkeypatch):
        from tests.test_board_store_link import FakeBoard

        fake = FakeBoard(None)

        class FakeSerial:
            def __init__(self, *args, **kwargs):
                pass

            def __enter__(self):
                return fake

            def __exit__(self, *exc):
                return False

        import serial

        monkeypatch.setattr(serial, "Serial", FakeSerial)
        return fake

    def test_a_changed_store_is_read_whole(self, port, config):
        port.store = board_blob(config)
        contact = board_sync.contact_board("/dev/cu.usbmodemXXXX", cached_store=lambda info: None)
        assert contact.store == port.store and contact.info.serial == "ser-0000"
        assert any(q.startswith(b"ORCA_CAL?0") for q in port.asked)

    def test_a_store_matching_the_cache_is_not_read_again(self, port, config):
        port.store = board_blob(config)
        contact = board_sync.contact_board("/dev/cu.usbmodemXXXX",
                                           cached_store=lambda info: port.store)
        assert contact.store == port.store
        assert not any(q.startswith(b"ORCA_CAL?0") for q in port.asked)

    def test_a_stale_cache_is_replaced_by_a_full_read(self, port, config):
        port.store = board_blob(config, sequence=5)
        stale = board_blob(config, sequence=4)
        contact = board_sync.contact_board("/dev/cu.usbmodemXXXX", cached_store=lambda info: stale)
        assert contact.store == port.store

    def test_a_lost_store_reply_at_first_contact_is_asked_again(self, port, config, monkeypatch):
        monkeypatch.setattr(board_store_link, "METADATA_TIMEOUT_S", 0.01)
        port.store = board_blob(config)
        lost = {"left": 1}
        write = type(port).write

        def lose_the_first_store_question(data):
            if bytes(data).strip() == b"ORCA_CAL?" and lost["left"]:
                lost["left"] -= 1
                return
            write(port, data)

        port.write = lose_the_first_store_question
        assert board_sync.contact_board("/dev/cu.usbmodemXXXX").store == port.store

    def test_a_board_without_a_store_still_names_its_hand(self, port):
        contact = board_sync.contact_board("/dev/cu.usbmodemXXXX")
        assert contact.info.serial == "ser-0000" and contact.store is None
        assert not contact.store_unread

    def test_a_store_read_that_fails_is_told_from_no_store(self, port, config, monkeypatch):
        port.store = board_blob(config)

        def times_out(link, metadata):
            raise TimeoutError("no reply")

        monkeypatch.setattr(board_store_link, "read_store_over_link", times_out)
        contact = board_sync.contact_board("/dev/cu.usbmodemXXXX", cached_store=lambda info: None)
        assert contact.info.serial == "ser-0000"
        assert contact.store is None and contact.store_unread


class TestWritingTheBoard:
    @pytest.fixture
    def board(self, tmp_path, monkeypatch, config):
        """The board behind the port: what the firmware tool last wrote, once it has."""
        from tests.test_board_store_link import FakeBoard

        sent = tmp_path / "sent.bin"

        class Board(FakeBoard):
            def write(self, data):
                if sent.exists() and self.serves_what_was_sent:
                    self.store = sent.read_bytes()
                super().write(data)

        fake = Board(pack({"calibrated": True, "motor_limits": {1: [0.0, 1.0]}},
                          identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6))
        fake.serves_what_was_sent = True

        class FakeSerial:
            def __init__(self, *args, **kwargs):
                pass

            def __enter__(self):
                return fake

            def __exit__(self, *exc):
                return False

        import serial

        monkeypatch.setattr(serial, "Serial", FakeSerial)
        monkeypatch.setattr(board_store_link, "METADATA_TIMEOUT_S", 0.01)
        monkeypatch.setattr(board_store_link, "LINE_TIMEOUT_S", 0.01)
        return fake

    @pytest.fixture
    def firmware(self, tmp_path, monkeypatch, board):
        """orca_firmware's store tool, as FW 4's restore behaves: the blob filed under
        ``--board-id`` is written only to a port answering as that board: ``answers_as``
        beside the tool when a test writes one (another board on the port by the time the
        tool runs), else the BID the board answered with when this fixture was made."""
        repo = tmp_path / "orca_firmware"
        tool = repo / "tools" / "bench" / "cal_store.py"
        tool.parent.mkdir(parents=True)
        log = tmp_path / "tool.log"
        tool.write_text(
            "import sys, pathlib\n"
            "here = pathlib.Path(__file__)\n"
            f"pathlib.Path({str(log)!r}).write_text(' '.join(sys.argv[1:]))\n"
            "d = sys.argv[sys.argv.index('--dir') + 1]\n"
            "b = sys.argv[sys.argv.index('--board-id') + 1]\n"
            "p = sys.argv[sys.argv.index('--port') + 1]\n"
            "answers = (here.with_name('answers_as').read_text().strip()\n"
            f"           if here.with_name('answers_as').exists() else {board.bid.decode()!r})\n"
            "if answers != b.upper():\n"
            "    print(f'calibration store: {p} answers as board {answers}, not {b.upper()}; '\n"
            "          'nothing was written (the dump is kept)', file=sys.stderr)\n"
            "    sys.exit(1)\n"
            f"pathlib.Path({str(tmp_path / 'sent.bin')!r}).write_bytes("
            "(pathlib.Path(d) / (b + '.bin')).read_bytes())\n"
            "sys.exit(int(here.with_name('rc').read_text() or 0)"
            " if here.with_name('rc').exists() else 0)\n")
        monkeypatch.setenv(board_push.FIRMWARE_REPO_ENV, str(repo))
        return tmp_path

    def calibrated(self, connect, config):
        hand = connect(board_blob(config))
        hand.calibrate(persist=True)
        hand.disconnect()
        return hand

    def test_the_hand_s_calibration_goes_onto_its_board(self, connect, config, firmware):
        hand = self.calibrated(connect, config)
        result = board_push.push_for_hand(hand)
        assert result.written and result.sequence == 7
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        doc = read_yaml(hand.config.calibration_path)
        assert sent.identity.serial == "ser-0000", "the board keeps its identity"
        assert sent.calibration["motor_limits"] == doc["motor_limits"]
        assert sent.calibration["calibrated_at"] == doc["calibrated_at"]
        assert sent.calibration["fingerprint"] == doc["fingerprint"]
        assert sent.calibration["joint_to_motor_ratios"], "older readers still get ratios"
        # What the board now holds is remembered, with each unit's dates (section 17).
        assert (hand_store.hand_dir("ser-0000") / "board.bin").read_bytes() == \
            (firmware / "sent.bin").read_bytes()
        assert sent.units == {"motor": {"measured_at": doc["calibrated_at"], "chosen_at": doc["calibrated_at"],
                                        "source": "measured"}}
        assert hand.units_info["motor"]["in_force"] == "computer"

    RIG_RANGES = {"measured_at": "2026-11-20T09:30:00Z", "source": "camera rig, run2",
                  "joint_roms": {"index_mcp": [-12.5, 91.25], "wrist": [-40.0, 30.0]}}

    def test_the_hand_s_measured_ranges_go_onto_its_board(self, connect, config, firmware):
        hand = self.calibrated(connect, config)
        hand_store.write_joint_ranges(hand.hand_dir, self.RIG_RANGES["joint_roms"],
                                      source=self.RIG_RANGES["source"],
                                      measured_at=self.RIG_RANGES["measured_at"],
                                      joint_ids=hand.config.joint_ids)
        assert board_push.push_for_hand(hand, with_file_ranges=True).written
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.joint_ranges == self.RIG_RANGES
        assert "joint_ranges" not in sent.calibration

    def test_a_calibration_push_keeps_the_board_s_ranges_whatever_the_file_holds(
            self, connect, config, firmware, board, capsys):
        """scripts/calibrate.py (cli.push_calibration_to_board) writes the calibration only: the
        file's ranges reach the board only through the rig console's guarded write."""
        from orca_core.utils import cli

        hand = self.calibrated(connect, config)
        board.store = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"),
                           sequence=6, joint_ranges=self.RIG_RANGES)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="a failed run", measured_at="2026-11-22T00:00:00Z",
                                      joint_ids=hand.config.joint_ids)
        assert cli.push_calibration_to_board(hand) is True
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.joint_ranges == self.RIG_RANGES, "the board's ranges, not the file's"
        assert sent.calibration["motor_limits"] == read_yaml(hand.config.calibration_path)["motor_limits"]
        assert board_push.push_for_hand(hand).written
        assert board_store.unpack((firmware / "sent.bin").read_bytes()).joint_ranges == self.RIG_RANGES
        assert "also written to the hand's own board" in capsys.readouterr().out

    def test_a_recalibration_keeps_the_ranges_the_board_holds(self, connect, config, firmware,
                                                              board):
        hand = self.calibrated(connect, config)
        board.store = pack({"calibrated": True, "motor_limits": {1: [0.0, 1.0]}},
                           identity=BoardIdentity(side="right", serial="ser-0000"),
                           sequence=6, joint_ranges=self.RIG_RANGES)
        assert not os.path.exists(os.path.join(hand.hand_dir, "joint_ranges.yaml"))
        assert board_push.push_for_hand(hand).written
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.joint_ranges == self.RIG_RANGES
        assert sent.calibration["motor_limits"] == read_yaml(hand.config.calibration_path)["motor_limits"]

    @pytest.mark.parametrize("with_file_ranges", [False, True])
    def test_a_store_that_cannot_be_read_is_not_written_over(self, connect, config, firmware,
                                                            board, monkeypatch, with_file_ranges):
        """What it holds could not be carried forward, so the write would erase it: a newer
        writer's sections and unit dates too, also when the rig console's write brings ranges."""
        hand = self.calibrated(connect, config)
        board.store = held = self._with_newer(
            pack({"calibrated": True, "motor_limits": {1: [0.0, 1.0]}},
                 identity=BoardIdentity(side="right", serial="ser-0000"),
                 sequence=6, joint_ranges=self.RIG_RANGES),
            self.PROVENANCE)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="camera rig, run3", measured_at="2026-11-22T00:00:00Z",
                                      joint_ids=hand.config.joint_ids)

        def times_out(link, metadata):
            raise TimeoutError("no reply")

        monkeypatch.setattr(board_store_link, "read_store_over_link", times_out)
        result = board_push.push_for_hand(hand, with_file_ranges=with_file_ranges)
        assert not result.written and "could not be read" in result.reason
        assert not (firmware / "tool.log").exists()
        assert board.store == held

    @pytest.mark.parametrize("measured_at", ["2026-11-20T09:30:00Z", "2026-11-22T00:00:00Z"])
    def test_the_hand_s_file_replaces_the_board_s_ranges_of_the_same_date_or_older(
            self, connect, config, firmware, board, measured_at):
        hand = self.calibrated(connect, config)
        board.store = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"),
                           sequence=6, joint_ranges=self.RIG_RANGES)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="camera rig, run3", measured_at=measured_at,
                                      joint_ids=hand.config.joint_ids)
        assert board_push.push_for_hand(hand, with_file_ranges=True).written
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.joint_ranges["joint_roms"] == {"index_pip": [0.0, 95.0]}
        assert sent.joint_ranges["source"] == "camera rig, run3"

    def test_the_hand_s_file_never_replaces_newer_ranges_on_the_board(self, connect, config,
                                                                      firmware, board):
        """Provisional, until the merge of file and board ranges is decided."""
        hand = self.calibrated(connect, config)
        board.store = held = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"),
                                  sequence=6, joint_ranges=self.RIG_RANGES)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="camera rig, run1", measured_at="2026-11-19T00:00:00Z",
                                      joint_ids=hand.config.joint_ids)
        result = board_push.push_for_hand(hand, with_file_ranges=True)
        assert not result.written
        assert "2026-11-20T09:30:00Z" in result.reason and "2026-11-19T00:00:00Z" in result.reason
        assert not (firmware / "tool.log").exists()
        assert board.store == held

    def test_the_operator_may_replace_newer_ranges_on_the_board(self, connect, config, firmware,
                                                                board):
        """Refused, the result names when the board's ranges were measured, so the operator can
        be asked; replace_newer (their explicit choice) writes the file's over them."""
        hand = self.calibrated(connect, config)
        board.store = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"),
                           sequence=6, joint_ranges=self.RIG_RANGES)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="camera rig, run1", measured_at="2026-11-19T00:00:00Z",
                                      joint_ids=hand.config.joint_ids)
        refused = board_push.push_for_hand(hand, with_file_ranges=True)
        assert not refused.written and refused.newer_on_board == "2026-11-20T09:30:00Z"
        result = board_push.push_for_hand(hand, replace_newer=True, with_file_ranges=True)
        assert result.written and result.newer_on_board == "2026-11-20T09:30:00Z"
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.joint_ranges["joint_roms"] == {"index_pip": [0.0, 95.0]}
        assert hand.board_joint_ranges["joint_roms"] == {"index_pip": [0.0, 95.0]}, \
            "the hand knows what its board holds now"
        assert hand.board_store_source == {"source": "written", "copy_from": None}
        written = sent.units["ranges"]
        assert written["measured_at"] == "2026-11-19T00:00:00Z" and written["source"] == \
            "written over newer ones on the board"
        assert read_yaml(os.path.join(hand.hand_dir, "joint_ranges.yaml"))["chosen"]["at"] == written["chosen_at"], \
            "chosen now, here as on the board"
        assert hand.joint_ranges_info["stored_on"] == "file"

    # --- sections of a newer writer (types 19 and up) --------------------------------

    PROVENANCE = (19, 3, b"run=r42;rig=pi;fit_px=0.31")
    QA = (23, 17, bytes(range(89)))
    MAP = {"format": 1, "kind": "coupled-hinge", "shape": "test",
           "knots": {"index_mcp": 0.4, "wrist": 0.5}, "offsets": {"index_mcp": 30.0, "wrist": -5.0},
           "lin": {"index_mcp": {"index_mcp": 100.0, "wrist": 2.0}, "wrist": {"wrist": 70.0}},
           "hinge": {"index_mcp": {"index_mcp": -3.0}}}

    @staticmethod
    def _with_newer(blob, *sections):
        from tests.test_board_store import TestSectionsOfANewerWriter

        return TestSectionsOfANewerWriter._with(None, blob, *sections)

    @staticmethod
    def _tail(blob, n):
        from tests.test_board_store import TestSectionsOfANewerWriter

        return TestSectionsOfANewerWriter._raw_sections(blob)[-n:]

    def test_a_rig_write_of_ranges_and_map_keeps_a_newer_writer_s_sections(self, connect, config,
                                                                           firmware, board):
        hand = self.calibrated(connect, config)
        board.store = self._with_newer(
            pack({"calibrated": True, "motor_limits": {1: [0.0, 1.0]}},
                 identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6),
            self.PROVENANCE, self.QA)
        hand_store.write_joint_ranges(hand.hand_dir, self.RIG_RANGES["joint_roms"],
                                      source=self.RIG_RANGES["source"],
                                      measured_at=self.RIG_RANGES["measured_at"],
                                      joint_ids=hand.config.joint_ids, joint_map=self.MAP)
        result = board_push.push_for_hand(hand, with_file_ranges=True)
        assert result.written, result.reason
        blob = (firmware / "sent.bin").read_bytes()
        assert self._tail(blob, 2) == [self.PROVENANCE, self.QA], "carried byte for byte, in order"
        sent = board_store.unpack(blob)
        assert sent.joint_ranges["joint_roms"] == self.RIG_RANGES["joint_roms"]
        assert sent.joint_ranges["joint_map"]["knots"] == self.MAP["knots"], "the map went on too"
        assert sent.identity.serial == "ser-0000" and blob[4] == 1

    def test_a_calibration_push_keeps_a_newer_writer_s_sections(self, connect, config, firmware,
                                                                board):
        from orca_core.utils import cli

        hand = self.calibrated(connect, config)
        board.store = self._with_newer(
            pack({}, identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6,
                 joint_ranges=self.RIG_RANGES),
            self.PROVENANCE)
        assert cli.push_calibration_to_board(hand) is True
        blob = (firmware / "sent.bin").read_bytes()
        assert self._tail(blob, 1) == [self.PROVENANCE]
        sent = board_store.unpack(blob)
        assert sent.joint_ranges == self.RIG_RANGES
        assert sent.calibration["motor_limits"] == read_yaml(hand.config.calibration_path)["motor_limits"]
        # And again from the store just written: what is carried stays carried.
        assert board_push.push_for_hand(hand).written
        assert self._tail((firmware / "sent.bin").read_bytes(), 1) == [self.PROVENANCE]

    def test_a_board_with_no_store_is_written_as_before(self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        board.store = None
        result = board_push.push_for_hand(hand)
        assert result.written and result.sequence == 1
        assert board_store.unpack((firmware / "sent.bin").read_bytes()).unknown_sections == ()

    def test_an_unreadable_store_refuses_a_rig_write_too(self, connect, config, firmware,
                                                         board, monkeypatch):
        """Review 4 Dec: nothing of it can be carried, so a rig write would drop a newer writer's
        sections; it went ahead before. Read again once the store reads, it goes on with them."""
        hand = self.calibrated(connect, config)
        board.store = held = self._with_newer(
            pack({}, identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6),
            self.PROVENANCE)
        real = board_store_link.read_store_over_link

        def times_out(link, metadata):
            raise TimeoutError("no reply")

        monkeypatch.setattr(board_store_link, "read_store_over_link", times_out)
        hand_store.write_joint_ranges(hand.hand_dir, self.RIG_RANGES["joint_roms"],
                                      source=self.RIG_RANGES["source"],
                                      measured_at=self.RIG_RANGES["measured_at"],
                                      joint_ids=hand.config.joint_ids)
        assert not board_push.push_for_hand(hand, with_file_ranges=True).written
        assert not board_push.push_for_hand(hand).written
        assert board.store == held and not (firmware / "tool.log").exists()
        monkeypatch.setattr(board_store_link, "read_store_over_link", real)
        assert board_push.push_for_hand(hand, with_file_ranges=True).written
        assert self._tail((firmware / "sent.bin").read_bytes(), 1) == [self.PROVENANCE]

    def test_a_write_that_would_not_fit_beside_them_is_refused_and_keeps_them(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        base = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6)
        board.store = held = self._with_newer(base, (40, 1, b"\x00" * (board_store.SLOT_BYTES - len(base) - 4)))
        assert len(held) == board_store.SLOT_BYTES
        result = board_push.push_for_hand(hand)
        assert not result.written
        assert "does not know (section type 40)" in result.reason and "nothing was written" in result.reason
        assert not (firmware / "tool.log").exists()
        assert board.store == held

    def test_a_calibration_too_big_on_its_own_is_not_blamed_on_them(self, connect, config, firmware,
                                                                    board, monkeypatch):
        hand = self.calibrated(connect, config)
        board.store = held = self._with_newer(
            pack({}, identity=BoardIdentity(side="right", serial="ser-0000"), sequence=6),
            self.PROVENANCE)
        monkeypatch.setattr(board_store, "SLOT_BYTES", 64)
        monkeypatch.setattr(board_store.pack, "__kwdefaults__",
                            {**board_store.pack.__kwdefaults__, "slot_bytes": 64})
        result = board_push.push_for_hand(hand)
        assert not result.written
        assert result.reason.startswith("this calibration cannot be stored on a board")
        assert board.store == held

    def test_a_unit_in_force_from_the_board_goes_back_with_its_own_dates(self, connect, config, firmware,
                                                                         board):
        units = {"motor": {"measured_at": "2026-11-10T08:00:00Z", "chosen_at": "2026-11-12T00:00:00Z",
                           "source": "restored"},
                 "touch": {"measured_at": "2026-11-11T00:00:00Z", "chosen_at": "2026-11-11T00:00:00Z",
                           "source": "measured"}}
        board.store = board_blob(config, units=units, zero=ZERO, joint_ranges=self.RIG_RANGES)
        hand = connect(board.store)
        hand.disconnect()
        assert hand.units_info["motor"]["in_force"] == "board"
        assert board_push.push_for_hand(hand).written
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert sent.calibration["motor_limits"] == board_store.unpack(board_blob(config)).calibration["motor_limits"]
        assert sent.calibration["sensor_offsets"] == {"thumb": [[1.0, 2.0, 3.0]]}
        assert sent.units == {**units, "ranges": {"measured_at": "2026-11-20T09:30:00Z",
                                                  "chosen_at": "2026-11-20T09:30:00Z", "source": None}}
        assert not os.path.exists(hand.config.calibration_path), "still nothing copied"

    def test_a_cleared_zero_goes_onto_the_board_as_one(self, connect, config, firmware, board):
        from orca_core import hand_units
        board.store = board_blob(config, zero=ZERO)
        hand = connect(board.store)
        hand.calibrate(persist=True)
        hand.keep_touch_zero(None)
        hand.disconnect()
        assert board_push.push_for_hand(hand).written
        sent = board_store.unpack((firmware / "sent.bin").read_bytes())
        assert "sensor_offsets" not in sent.calibration and sent.units["touch"]["source"] == "cleared"
        assert hand_units.board_contents(sent)["touch"] == {}

    def test_replace_newer_changes_nothing_when_the_board_is_not_newer(self, connect, config,
                                                                       firmware):
        hand = self.calibrated(connect, config)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]},
                                      source="camera rig", measured_at="2026-11-19T00:00:00Z",
                                      joint_ids=hand.config.joint_ids)
        result = board_push.push_for_hand(hand, replace_newer=True, with_file_ranges=True)
        assert result.written and result.newer_on_board is None

    @pytest.mark.parametrize("board_at, file_at, newer", [
        ("2026-11-20T09:30:00Z", "2026-11-19T00:00:00Z", True),
        ("2026-11-20T09:30:00Z", "2026-11-20T09:30:00Z", False),
        ("2026-11-20T09:30:00+01:00", "2026-11-20T09:00:00Z", False),
        (None, "2026-11-19T00:00:00Z", False),
        ("2026-11-20T09:30:00Z", None, True),       # an undated file is older than any dated version
    ])
    def test_which_ranges_are_newer(self, board_at, file_at, newer):
        roms = {"joint_roms": {"index_mcp": [0.0, 90.0]}}
        assert board_push.newer_on_board({"measured_at": board_at, **roms},
                                         {"measured_at": file_at, **roms}) is newer
        assert board_push.newer_on_board(None, {"measured_at": file_at, **roms}) is False

    def test_ranges_chosen_on_the_board_later_are_newer(self):
        roms = {"joint_roms": {"index_mcp": [0.0, 90.0]}}
        board = {"measured_at": "2026-11-18T00:00:00Z", **roms}
        mine = {"measured_at": "2026-11-19T00:00:00Z", **roms}
        later = {"ranges": {"measured_at": "2026-11-18T00:00:00Z", "chosen_at": "2026-11-20T00:00:00Z"}}
        assert not board_push.newer_on_board(board, mine)
        assert board_push.newer_on_board(board, mine, later)

    def test_with_ranges_nowhere_the_board_holds_none(self, connect, config, firmware):
        hand = self.calibrated(connect, config)
        assert board_push.push_for_hand(hand).written
        assert board_store.unpack((firmware / "sent.bin").read_bytes()).joint_ranges is None

    def test_without_a_firmware_checkout_nothing_is_written(self, connect, config, monkeypatch, tmp_path):
        monkeypatch.setenv(board_push.FIRMWARE_REPO_ENV, str(tmp_path / "nowhere"))
        result = board_push.push_for_hand(self.calibrated(connect, config))
        assert not result.written and "no orca_firmware checkout at" in result.reason
        assert str(tmp_path / "nowhere") in result.reason

    def test_a_checkout_without_the_store_tool_is_named_as_such(self, connect, config, monkeypatch, tmp_path):
        (tmp_path / "orca_firmware" / "tools" / "bench").mkdir(parents=True)
        monkeypatch.setenv(board_push.FIRMWARE_REPO_ENV, str(tmp_path / "orca_firmware"))
        result = board_push.push_for_hand(self.calibrated(connect, config))
        assert not result.written
        assert result.reason == (f"the orca_firmware checkout at {tmp_path / 'orca_firmware'} "
                                 "has no tools/bench/cal_store.py")

    def test_a_tool_failure_is_reported_not_raised(self, connect, config, firmware):
        (firmware / "orca_firmware" / "tools" / "bench" / "rc").write_text("3")
        result = board_push.push_for_hand(self.calibrated(connect, config))
        assert not result.written and result.reason

    def test_a_lost_reply_is_asked_again_and_the_write_beats_the_board_s_sequence(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        lost = {"left": 1}
        write = type(board).write

        def lose_the_first_store_question(data):
            if bytes(data).strip() == b"ORCA_CAL?" and lost["left"]:
                lost["left"] -= 1
                return
            write(board, data)

        board.write = lose_the_first_store_question
        result = board_push.push_for_hand(hand)
        assert result.written and result.sequence == 7

    @pytest.mark.parametrize("silent_to", [b"ORCA_CAL?", b"ORCA_INFO?"])
    def test_a_board_that_will_not_say_what_it_holds_or_who_it_is_is_not_written(
            self, connect, config, firmware, board, silent_to):
        hand = self.calibrated(connect, config)
        if silent_to == b"ORCA_INFO?":
            board.answers_info = False
            board.store = b"OHC1" + b"\x00" * 40       # unreadable: no identity in it
        write = type(board).write
        board.write = lambda data: None if bytes(data).strip() == silent_to else write(board, data)
        result = board_push.push_for_hand(hand)
        assert not result.written and result.reason
        assert not (firmware / "tool.log").exists()

    def test_a_write_the_board_does_not_serve_is_not_reported_written(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        board.serves_what_was_sent = False
        result = board_push.push_for_hand(hand)
        assert not result.written
        cache = hand_store.hand_dir("ser-0000") / "board.bin"
        assert cache.read_bytes() != (firmware / "sent.bin").read_bytes()

    def test_a_hand_without_a_board_is_skipped(self, model_dir, firmware, monkeypatch):
        monkeypatch.setattr(BoardedHand, "contact", board_sync.NO_BOARD)
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        hand.connect()
        result = board_push.push_for_hand(hand)
        assert not result.written and "no board" in result.reason
        assert not (firmware / "tool.log").exists()

    # The board a write goes to: the one the hand connected with, by its board id (BID).

    def test_the_write_is_addressed_to_the_board_the_hand_connected_with(
            self, connect, config, firmware):
        """By its board id, not the hand's serial: FW 4's tool writes only to a port answering
        as the board the blob is filed under."""
        hand = self.calibrated(connect, config)
        assert hand.board_id == "0123456789ABCDEF" and hand.hand_id == "ser-0000"
        result = board_push.push_for_hand(hand)
        assert result.written, result.reason
        argv = (firmware / "tool.log").read_text().split()
        assert argv[argv.index("--board-id") + 1] == "0123456789ABCDEF"
        assert "ser-0000" not in argv

    def test_a_port_answering_as_another_board_is_not_written(self, connect, config, firmware,
                                                             board):
        """The port now belongs to another board: refused before the tool runs, so also with
        the older store tool, which does not check."""
        hand = self.calibrated(connect, config)
        held = board.store
        board.bid = b"1111222233334444"
        result = board_push.push_for_hand(hand)
        assert not result.written
        assert "answers as board 1111222233334444, not 0123456789ABCDEF" in result.reason
        assert not (firmware / "tool.log").exists()
        assert board.store == held

    def test_a_board_swapped_in_before_the_tool_writes_is_refused_by_the_tool(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        held = board.store
        (firmware / "orca_firmware" / "tools" / "bench" / "answers_as").write_text("1111222233334444")
        result = board_push.push_for_hand(hand)
        assert not result.written
        assert "answers as board 1111222233334444, not 0123456789ABCDEF" in result.reason
        assert not (firmware / "sent.bin").exists() and board.store == held

    def test_a_board_that_no_longer_names_itself_is_not_written(self, connect, config, firmware,
                                                               board):
        hand = self.calibrated(connect, config)
        board.answers_info = False          # its store still names the hand: only the BID is missing
        result = board_push.push_for_hand(hand)
        assert not result.written and "(no board id)" in result.reason
        assert not (firmware / "tool.log").exists()

    def test_a_hand_whose_board_reported_no_board_id_is_not_written(
            self, model_dir, config, firmware, monkeypatch):
        """The write could not be addressed: the hand's serial is no board id."""
        no_bid = OrcaBoardInfo(role="motor", side="right", hw_version=210, serial="ser-0000")
        monkeypatch.setattr(BoardedHand, "contact",
                            board_sync.BoardContact(info=no_bid, store=board_blob(config)))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0]
        hand.calibrate(persist=True)
        hand.disconnect()
        assert hand.board_hand_id == "ser-0000" and hand.board_id is None
        result = board_push.push_for_hand(hand)
        assert not result.written and "board id of hand ser-0000's board is not known" in result.reason
        assert not (firmware / "tool.log").exists()

    def test_the_board_id_is_named_as_the_firmware_does(self, model_dir, config, firmware,
                                                        monkeypatch):
        """Upper case, as FW 4's tool compares it."""
        lower = OrcaBoardInfo(role="motor", side="right", hw_version=210, serial="ser-0000",
                              board_id="0123456789abcdef")
        monkeypatch.setattr(BoardedHand, "contact",
                            board_sync.BoardContact(info=lower, store=board_blob(config)))
        hand = BoardedHand(config_path=str(model_dir / "config.yaml"))
        assert hand.connect()[0]
        hand.calibrate(persist=True)
        hand.disconnect()
        assert hand.board_id == "0123456789ABCDEF"
        assert board_push.push_for_hand(hand).written
        argv = (firmware / "tool.log").read_text().split()
        assert argv[argv.index("--board-id") + 1] == "0123456789ABCDEF"
        assert board_push.push(hand.hand_id, hand.config.port, {"motor_limits": {1: [0.0, 1.0]}},
                               board_id="0123456789abcdef").written
        argv = (firmware / "tool.log").read_text().split()
        assert argv[argv.index("--board-id") + 1] == "0123456789ABCDEF"

    def test_a_mock_hand_has_no_board_id(self, model_dir):
        hand = MockOrcaHand(config_path=str(model_dir / "config.yaml"))
        assert hand.board_id is None and hand.board_hand_id is None


class WritableBoard:
    """A running FW 4 board's motor port as orca_firmware's store tool sees it (``write``,
    ``read(timeout)``, ``close``): ``ORCA_INFO?`` and ``ORCA_CAL?`` answered by ``board``
    (tests.test_board_store_link.FakeBoard), and ``ORCA_CAL:`` writes landing in its store on
    ``END``, the way usb_to_dynamixel_dual_cdc.ino takes them."""

    def __init__(self, board):
        self.board = board
        self.pending = None

    def write(self, data):
        for line in bytes(data).split(b"\n"):
            if line.startswith(b"ORCA_CAL:"):
                self.board.out += b"ORCA:OK\n" if self._take(line[len(b"ORCA_CAL:"):]) else b"ORCA:ERR\n"
            elif line:
                self.board.write(line + b"\n")

    def _take(self, command):
        if command.startswith(b"BEGIN;"):
            self.pending = b""
            return True
        if command.startswith(b"D;") and self.pending is not None:
            self.pending += bytes.fromhex(command.split(b";")[3].decode())
            return True
        if command == b"END" and self.pending is not None:
            self.board.store, self.pending = self.pending, None
            return True
        return False

    def read(self, _timeout):
        return self.board.read(None)

    def close(self):
        pass


class TestTheFirmwareStoreTool:
    """orca_firmware's own tools/bench/cal_store.py restore, run in this process on the argv
    board_push builds, against the board modelled here: never a real port. Needs an
    orca_firmware checkout whose tool checks the board id (FW 4's), named by
    ORCA_TEST_FIRMWARE_REPO; skipped without one."""

    board = TestWritingTheBoard.board
    calibrated = TestWritingTheBoard.calibrated

    @pytest.fixture
    def firmware(self, tmp_path, monkeypatch, board, request):
        """Where each run of the tool leaves its argv (``runs/<n>``)."""
        import contextlib
        import importlib
        import io
        import subprocess
        from pathlib import Path
        from types import SimpleNamespace

        repo = os.environ.get("ORCA_TEST_FIRMWARE_REPO")
        if not repo:
            pytest.skip("ORCA_TEST_FIRMWARE_REPO names no orca_firmware checkout")
        tool = Path(repo) / board_push.TOOL_RELATIVE_PATH
        if not tool.is_file() or "answers as board" not in tool.read_text():
            pytest.skip(f"{tool} is not FW 4's store tool, which checks the board id")
        def drop_the_tool_s_modules():          # cal_store, ports, samba, ...: nothing else
            for name, module in list(sys.modules.items()):
                if Path(getattr(module, "__file__", None) or "/").resolve().parent == tool.parent.resolve():
                    del sys.modules[name]

        request.addfinalizer(drop_the_tool_s_modules)
        monkeypatch.syspath_prepend(str(tool.parent))
        cal_store = importlib.import_module("cal_store")

        def no_real_port(*args, **kwargs):
            raise AssertionError("the store tool opened a port of its own")

        monkeypatch.setattr(cal_store.ports, "Port", no_real_port)
        monkeypatch.setattr(cal_store, "_wait_for_application", lambda path, wait: WritableBoard(board))
        runs = tmp_path / "runs"

        def run(command, capture_output, text, timeout):
            assert command[1] == str(tool)
            runs.mkdir(exist_ok=True)
            (runs / str(len(list(runs.iterdir())))).write_text(" ".join(command[2:]))
            if board.swapped_to:
                board.bid = board.swapped_to
            out, err = io.StringIO(), io.StringIO()
            with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                rc = cal_store.main(command[2:])
            return subprocess.CompletedProcess(command, rc, out.getvalue(), err.getvalue())

        board.swapped_to = None
        monkeypatch.setattr(board_push, "firmware_tool", lambda: tool)
        # Only board_push's subprocess: the stdlib module stays as it is for everything else.
        monkeypatch.setattr(board_push, "subprocess",
                            SimpleNamespace(run=run, SubprocessError=subprocess.SubprocessError))
        return runs

    def test_the_write_is_addressed_to_the_board_the_hand_connected_with(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        result = board_push.push_for_hand(hand)
        assert result.written, result.reason
        assert board.store == result.blob, "the tool wrote it and the board serves it"
        assert board_store.unpack(board.store).identity.serial == "ser-0000"
        assert "--board-id 0123456789ABCDEF" in (firmware / "0").read_text()

    def test_a_port_answering_as_another_board_is_not_written(self, connect, config, firmware,
                                                             board):
        hand = self.calibrated(connect, config)
        held = board.store
        board.bid = b"1111222233334444"
        result = board_push.push_for_hand(hand)
        assert not result.written and "answers as board 1111222233334444" in result.reason
        assert not firmware.exists(), "the tool never ran"
        assert board.store == held

    def test_a_board_swapped_in_before_the_tool_writes_is_refused_by_the_tool(
            self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        held = board.store
        board.swapped_to = b"1111222233334444"
        result = board_push.push_for_hand(hand)
        assert not result.written
        assert result.reason == (f"calibration store: {hand.config.port} answers as board 1111222233334444, "
                                 "not 0123456789ABCDEF; nothing was written (the dump is kept)")
        assert board.store == held


class TestAHandWhoseCalibrationABoardCannotHold:
    def test_it_is_said_before_the_run(self, connect, capsys):
        from orca_core.utils import cli

        from types import SimpleNamespace

        hand = connect(None)
        assert cli.board_store_problem(hand) is None
        odd = SimpleNamespace(board_hand_id="ser-0000",
                              config=SimpleNamespace(joint_ids=["index_mcp"], motor_ids=[1, 300]))
        assert "0-255" in cli.board_store_problem(odd)
        assert "this computer only" in capsys.readouterr().out
        odd.board_hand_id = None
        assert cli.board_store_problem(odd) is None, "no board, nothing to say"

    def test_a_push_that_fails_never_ends_the_run_in_a_traceback(self, connect, capsys,
                                                                  monkeypatch):
        from orca_core.utils import cli

        def broken(hand, **kwargs):
            raise board_store.BoardStoreError("joint name 'é' is not plain ASCII")

        monkeypatch.setattr(board_push, "push_for_hand", broken)
        assert cli.push_calibration_to_board(connect(None)) is False
        assert "this computer only" in capsys.readouterr().out


def test_calibrate_script_pushes_only_after_a_finished_real_run():
    """The rule lives in the script: --mock and an interrupted run never write a board."""
    source = open(os.path.join(os.path.dirname(os.path.dirname(__file__)), "scripts",
                               "calibrate.py")).read()
    assert "if finished and not args.mock:\n        push_calibration_to_board(hand)" in source
