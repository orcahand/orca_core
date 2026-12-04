"""Every board write keeps the board's store from just before and just after it, byte for byte,
with where the write came from and how it ended (orca_core.board_dumps), and a record that cannot
be kept never stops or fails the write. No hardware: the board behind the port and the firmware
tool are test_board_sync's fakes."""

import hashlib
import json
import os
from pathlib import Path

import pytest

from orca_core import board_dumps, board_push, board_store, board_store_link, hand_store
from orca_core.board_store import BoardIdentity, pack
from tests import test_board_sync as sync
from tests.test_board_sync import config, connect, model_dir  # noqa: F401  (fixtures)

WRITING = sync.TestWritingTheBoard     # its fixtures: the board behind the port, the firmware tool
RIG_RANGES = WRITING.RIG_RANGES
CONSOLE = {"by": "orca_ui board_write", "operation": "board_write-1a2b3c4d",
           "ranges_run": "rigs/RIG/runs/ser-0000/20261204-101500"}


def sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def only_write(hand) -> Path:
    writes = sorted(board_dumps.folder_of(hand.hand_dir).iterdir())
    assert len(writes) == 1, writes
    return writes[0]


def record_of(folder) -> dict:
    return json.loads((Path(folder) / board_dumps.RECORD).read_text())


class TestEachBoardWriteIsRecorded:
    board = WRITING.board
    firmware = WRITING.firmware
    calibrated = WRITING.calibrated

    @pytest.fixture
    def opened(self, board, monkeypatch):
        """Every port the write opens."""
        import serial
        fake, ports = serial.Serial, []

        def counting(port, *args, **kwargs):
            ports.append(port)
            return fake(port, *args, **kwargs)
        monkeypatch.setattr(serial, "Serial", counting)
        return ports

    def ranged(self, connect, config, board):
        hand = self.calibrated(connect, config)
        hand_store.write_joint_ranges(hand.hand_dir, RIG_RANGES["joint_roms"], source=RIG_RANGES["source"],
                                      measured_at=RIG_RANGES["measured_at"], joint_ids=hand.config.joint_ids)
        return hand

    def test_the_console_s_write_keeps_the_store_before_and_after_with_its_provenance(
            self, connect, config, firmware, board, opened, monkeypatch):
        """push_for_hand as the rig console's board write calls it."""
        monkeypatch.setenv("ORCA_RIG_CODE", "8084246")
        monkeypatch.setenv("ORCA_RIG_UI", "4eb19a03")
        deployed = firmware / "DEPLOYED"
        deployed.write_text("ORCA_RIG_CODE=8084246\nORCA_RIG_UI=4eb19a03\nORCA_RIG_FIRMWARE=63d6827\n")
        monkeypatch.setenv("ORCA_RIG_DEPLOYED", str(deployed))
        hand = self.ranged(connect, config, board)
        before = board.store
        result = board_push.push_for_hand(hand, with_file_ranges=True, source=CONSOLE)
        assert result.written and result.sequence == 7 and result.dump_errors == ()

        folder = only_write(hand)
        assert result.dump == str(folder)
        assert folder.parent == Path(hand_store.hand_dir("ser-0000")) / "archive" / "board_writes"
        sent = (firmware / "sent.bin").read_bytes()
        assert (folder / "before.bin").read_bytes() == before, "byte for byte, as the board held it"
        assert (folder / "written.bin").read_bytes() == sent
        assert (folder / "after.bin").read_bytes() == sent == board.store, "read back off the board"

        r = record_of(folder)
        assert (r["kind"], r["state"], r["schema"]) == ("board_write", "done", 1)
        assert r["started_at"].endswith("Z") and r["ended_at"] >= r["started_at"]
        assert r["host"] and r["pid"] == os.getpid()
        assert r["hand"]["id"] == "ser-0000" and r["hand"]["board_id"] == "0123456789ABCDEF"
        assert r["before"]["serial"] == "ser-0000" and r["before"]["board_answers_as"] == "0123456789ABCDEF"
        assert (r["before"]["sequence"], r["after"]["sequence"]) == (6, 7)
        assert r["before"]["sha256"] == sha(before) and r["after"]["sha256"] == sha(sent)
        assert r["before"]["crc"] == "%04X" % board_store.crc16(before)
        assert r["after"]["crc"] == r["after"]["board_reported"]["crc"] == "%04X" % board_store.crc16(sent)
        assert r["before"]["file"] == "before.bin" and r["after"]["file"] == "after.bin"
        assert r["after"]["decoded"]["ranges_source"] == RIG_RANGES["source"]
        assert r["source"] == CONSOLE
        w = r["written"]
        assert w["joint_ranges_from"] == "this computer's joint ranges"
        assert (w["joint_ranges_measured_at"], w["joint_ranges_source"]) == (RIG_RANGES["measured_at"],
                                                                             RIG_RANGES["source"])
        assert w["calibration"]["calibrated_at"] == read_calibrated_at(hand)
        assert w["sha256"] == sha(sent) and w["sequence_sent"] == 7 and not w["replace_newer"]
        ranges_file = Path(hand.hand_dir) / "joint_ranges.yaml"
        assert r["request"]["joint_ranges_file"] == {"path": str(ranges_file),
                                                     "sha256": sha(ranges_file.read_bytes())}
        assert r["request"]["with_file_ranges"] and r["request"]["motor_calibration_in_force"] == "computer"
        assert r["code"]["ORCA_RIG_CODE"] == "8084246" and r["code"]["ORCA_RIG_UI"] == "4eb19a03"
        assert r["code"]["deployed"]["ORCA_RIG_FIRMWARE"] == "63d6827"
        assert len(r["code"]["orca_core_checkout_commit"] or "") == 40, "this checkout's, read from its files"
        assert r["tool"]["returncode"] == 0 and "restore" in r["tool"]["command"]
        assert r["outcome"] == {"written": True, "reason": None, "sequence": 7, "size": len(sent),
                                "newer_on_board": None, "serves_written": True}
        assert r["dump_errors"] == []
        assert opened == [hand.config.port] * 2, \
            "the two opens a write always made (read the board, read it back), of its own port only"

    def test_the_calibrate_script_s_push_is_recorded_too(self, connect, config, firmware, board):
        from orca_core.utils import cli
        hand = self.calibrated(connect, config)
        assert cli.push_calibration_to_board(hand) is True
        r = record_of(only_write(hand))
        assert r["source"]["by"].startswith("calibrate") and isinstance(r["source"]["argv"], list)
        assert r["written"]["joint_ranges_from"] == "kept from the board"
        assert r["outcome"]["written"] and r["request"]["with_file_ranges"] is False

    def test_a_board_with_no_store_is_recorded_as_holding_none(self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        board.store = None
        assert board_push.push_for_hand(hand).written
        folder = only_write(hand)
        r = record_of(folder)
        assert not (folder / "before.bin").exists() and r["before"]["holds"].startswith("nothing")
        assert (folder / "after.bin").read_bytes() == board.store and r["after"]["sequence"] == 1

    def test_a_refused_write_keeps_what_the_board_held_and_why(self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        board.store = held = pack({}, identity=BoardIdentity(side="right", serial="ser-0000"),
                                  sequence=6, joint_ranges=RIG_RANGES)
        hand_store.write_joint_ranges(hand.hand_dir, {"index_pip": [0.0, 95.0]}, source="camera rig, run1",
                                      measured_at="2026-11-19T00:00:00Z", joint_ids=hand.config.joint_ids)
        result = board_push.push_for_hand(hand, with_file_ranges=True, source=CONSOLE)
        assert not result.written and result.newer_on_board
        folder = only_write(hand)
        assert (folder / "before.bin").read_bytes() == held
        assert not (folder / "written.bin").exists() and not (folder / "after.bin").exists()
        r = record_of(folder)
        assert r["state"] == "done" and r["written"] is None and r["tool"] is None and r["after"] is None
        assert r["outcome"]["written"] is False and r["outcome"]["reason"] == result.reason
        assert r["outcome"]["newer_on_board"] == RIG_RANGES["measured_at"]

    def test_a_store_that_cannot_be_read_refuses_the_rig_write_and_is_kept_as_served(
            self, connect, config, firmware, board):
        """No write goes over a store that cannot be read, the rig console's neither (review 4 Dec):
        the record keeps the bytes the board served, and why they could not be read."""
        hand = self.ranged(connect, config, board)
        board.store = held = b"OHC1" + b"\x00" * 40
        result = board_push.push_for_hand(hand, with_file_ranges=True, source=CONSOLE)
        assert not result.written and "could not be read" in result.reason
        assert board.store == held and not (firmware / "tool.log").exists()
        folder = only_write(hand)
        assert (folder / "before.bin").read_bytes() == held and not (folder / "written.bin").exists()
        r = record_of(folder)
        assert r["before"]["decoded"]["error"] and r["written"] is None and r["tool"] is None
        assert r["outcome"]["written"] is False and r["outcome"]["reason"] == result.reason

    def test_a_write_refused_before_the_board_is_read_leaves_nothing(self, connect, config, monkeypatch, tmp_path):
        monkeypatch.setenv(board_push.FIRMWARE_REPO_ENV, str(tmp_path / "nowhere"))
        hand = self.calibrated(connect, config)
        result = board_push.push_for_hand(hand)
        assert not result.written and result.dump is None
        assert not board_dumps.folder_of(hand.hand_dir).exists()

    def test_a_failed_tool_is_recorded_and_the_board_is_not_read_again(self, connect, config, firmware, board,
                                                                       monkeypatch):
        (firmware / "orca_firmware" / "tools" / "bench" / "rc").write_text("3")
        monkeypatch.setattr(board_push, "board_read_back", lambda *a, **k: pytest.fail("read the port again"))
        hand = self.calibrated(connect, config)
        result = board_push.push_for_hand(hand)
        assert not result.written
        folder = only_write(hand)
        r = record_of(folder)
        assert r["tool"]["returncode"] == 3 and (folder / "written.bin").exists()
        assert not (folder / "after.bin").exists() and "not read" in r["after"]["not_read"]
        assert r["outcome"]["written"] is False

    def test_another_board_on_the_port_is_not_kept(self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        board.bid = b"FEDCBA9876543210"
        result = board_push.push_for_hand(hand)
        assert not result.written
        folder = only_write(hand)
        r = record_of(folder)
        assert not (folder / "before.bin").exists() and r["before"]["file"] is None
        assert "not this hand's" in r["before"]["not_kept"]
        assert set(r["before"]) == {"board_answers_as", "file", "not_kept"}, "nothing of the other board's store"

    def test_a_board_that_serves_another_store_is_not_read_in_full(self, connect, config, firmware, board,
                                                                   monkeypatch):
        board.serves_what_was_sent = False
        hand = self.calibrated(connect, config)
        before = board.store
        real, reads = board_store_link.read_store_over_link, []
        monkeypatch.setattr(board_store_link, "read_store_over_link",
                            lambda *a, **k: (reads.append(1), real(*a, **k))[1])
        result = board_push.push_for_hand(hand)
        assert not result.written
        folder = only_write(hand)
        r = record_of(folder)
        assert not (folder / "after.bin").exists() and r["after"]["serves_written"] is False
        assert r["after"]["board_reported"]["crc"] == "%04X" % board_store.crc16(before), \
            "what it reported is kept: here, still the store it held"
        assert len(reads) == 1, "the store was read in full before the write only"

    def test_bytes_read_back_that_differ_from_what_was_sent_are_not_served(self, connect, config, firmware,
                                                                            board, monkeypatch):
        """A CRC and length that match by chance: the full read tells, and says so."""
        hand = self.calibrated(connect, config)
        real, reads = board_store_link.read_store_over_link, []

        def second_differs(link, metadata=None, *a, **k):
            reads.append(1)
            got = real(link, metadata, *a, **k)
            return got if len(reads) == 1 else bytes([got[0] ^ 0xFF]) + got[1:]
        monkeypatch.setattr(board_store_link, "read_store_over_link", second_differs)
        result = board_push.push_for_hand(hand)
        assert not result.written and "does not serve" in result.reason
        folder = only_write(hand)
        r = record_of(folder)
        assert r["after"]["serves_written"] is False and "differ" in r["after"]["differs_from_written"]
        assert (folder / "after.bin").read_bytes() != (folder / "written.bin").read_bytes()

    def test_a_write_interrupted_during_the_tool_leaves_a_record_that_says_so(self, connect, config, firmware,
                                                                              board, monkeypatch):
        hand = self.calibrated(connect, config)
        seen = {}

        def interrupted(command, **kwargs):
            seen["record"] = record_of(only_write(hand))
            raise KeyboardInterrupt
        monkeypatch.setattr(board_push, "subprocess",
                            type("S", (), {"run": staticmethod(interrupted),
                                           "SubprocessError": __import__("subprocess").SubprocessError}))
        with pytest.raises(KeyboardInterrupt):
            board_push.push_for_hand(hand)
        running = seen["record"]
        assert running["state"] == "running" and running["tool"]["started_at"] and running["before"]["file"]
        assert running["written"]["file"] == "written.bin", "saved before the tool ran"
        r = record_of(only_write(hand))
        assert r["state"] == "done" and r["outcome"]["written"] is False
        assert "KeyboardInterrupt" in r["outcome"]["reason"]

    def test_a_read_back_that_fails_after_a_good_write_is_recorded_and_the_write_stands(
            self, connect, config, firmware, board, monkeypatch):
        hand = self.calibrated(connect, config)
        real, reads = board_store_link.read_store_over_link, []

        def second_fails(link, metadata=None, *a, **k):
            reads.append(1)
            if len(reads) > 1:
                raise OSError("the board would not read back chunk 3 of its calibration store")
            return real(link, metadata, *a, **k)
        monkeypatch.setattr(board_store_link, "read_store_over_link", second_fails)
        result = board_push.push_for_hand(hand)
        assert result.written, "the board serves what was sent (its CRC): the full read is only the record's"
        r = record_of(only_write(hand))
        assert "chunk 3" in r["after"]["read_error"] and r["after"]["serves_written"] is True
        assert r["outcome"]["serves_written"] is True

    def test_a_record_that_cannot_be_made_never_fails_the_write(self, connect, config, firmware, board):
        hand = self.calibrated(connect, config)
        parent = board_dumps.folder_of(hand.hand_dir)
        parent.parent.mkdir(parents=True, exist_ok=True)
        parent.write_text("in the way")                       # the folder cannot be made
        result = board_push.push_for_hand(hand)
        assert result.written and result.dump is None
        assert result.dump_errors and "start" in result.dump_errors[0]

    def test_a_record_step_that_fails_is_noted_and_the_write_goes_on(self, connect, config, firmware, board,
                                                                     monkeypatch):
        hand = self.calibrated(connect, config)
        real = board_dumps.describe_store
        calls = []

        def broken_once(raw):
            calls.append(1)
            if len(calls) == 2:                                  # the store sent
                raise RuntimeError("disk full")
            return real(raw)
        monkeypatch.setattr(board_dumps, "describe_store", broken_once)
        result = board_push.push_for_hand(hand)
        assert result.written
        folder = only_write(hand)
        r = record_of(folder)
        assert r["dump_errors"] == ["written: RuntimeError: disk full"]
        assert (folder / "before.bin").exists() and (folder / "after.bin").exists()
        assert r["outcome"]["written"]

    def test_a_record_that_cannot_be_written_to_disk_never_fails_the_write(self, connect, config, firmware, board,
                                                                           monkeypatch):
        hand = self.calibrated(connect, config)

        def no_space(*a, **k):
            raise OSError(28, "No space left on device")
        monkeypatch.setattr(board_dumps, "write_bytes_atomic", no_space)
        monkeypatch.setattr(board_dumps, "write_text_atomic", no_space)
        result = board_push.push_for_hand(hand)
        assert result.written and result.sequence == 7
        assert any("No space left" in e for e in result.dump_errors)

    def test_two_writes_in_one_second_keep_two_records(self, connect, config, firmware, board, monkeypatch):
        from datetime import datetime, timezone
        at = datetime(2026, 12, 4, 18, 30, 12, tzinfo=timezone.utc)
        monkeypatch.setattr(board_dumps, "utc_now", lambda: at)
        hand = self.calibrated(connect, config)
        first = board_push.push_for_hand(hand)
        second = board_push.push_for_hand(hand)
        assert first.written and second.written
        assert [Path(first.dump).name, Path(second.dump).name] == ["20261204T183012Z", "20261204T183012Z-002"]
        assert (Path(second.dump) / "before.bin").read_bytes() == (Path(first.dump) / "after.bin").read_bytes()
        assert record_of(second.dump)["before"]["sequence"] == 7


def read_calibrated_at(hand):
    from orca_core.utils import read_yaml
    return read_yaml(hand.config.calibration_path)["calibrated_at"]


class TestARecordWithoutAHandObject:
    def test_push_files_its_record_under_the_hand_id(self, tmp_path):
        hand_store.hand_dir("ser-0042").mkdir(parents=True)
        dump = board_dumps.BoardWriteDump("ser-0042", None, {"by": "test"})
        dump.start("/dev/fake", "0123456789ABCDEF")
        assert dump.folder.parent == Path(hand_store.hand_dir("ser-0042")) / "archive" / "board_writes"
        result = dump.finish(board_push.PushResult(False, "refused"))
        assert result.dump == str(dump.folder) and record_of(dump.folder)["outcome"]["reason"] == "refused"

    def test_a_hand_without_a_folder_gets_none_from_its_record(self):
        """A folder made for the record would be taken for a hand this computer knows."""
        dump = board_dumps.BoardWriteDump("ser-0043", None, {"by": "test"})
        dump.start("/dev/fake", "0123456789ABCDEF")
        result = dump.finish(board_push.PushResult(True, sequence=2))
        assert result.written and result.dump is None and "no folder" in result.dump_errors[0]
        assert not hand_store.hand_dir("ser-0043").exists()

    def test_a_value_json_cannot_hold_spoils_only_its_own_section(self, tmp_path):
        hand_store.hand_dir("ser-0044").mkdir(parents=True)
        dump = board_dumps.BoardWriteDump("ser-0044", None, {"by": "test"})
        dump.start("/dev/fake", "0123456789ABCDEF")
        dump.note("odd", {("a", 1): "a tuple key"})
        dump.finish(board_push.PushResult(False, "refused"))
        r = record_of(dump.folder)
        assert "unrecorded" in r["request"]["odd"] and r["outcome"]["reason"] == "refused"

    def test_the_checkout_commit_is_read_from_its_files(self, tmp_path):
        repo = tmp_path / "repo"
        (repo / ".git" / "refs" / "heads").mkdir(parents=True)
        (repo / ".git" / "HEAD").write_text("ref: refs/heads/main\n")
        (repo / ".git" / "refs" / "heads" / "main").write_text("a" * 40 + "\n")
        (repo / "pkg").mkdir()
        assert board_dumps.git_head(repo / "pkg") == "a" * 40
        (repo / ".git" / "refs" / "heads" / "main").unlink()
        (repo / ".git" / "packed-refs").write_text("# pack-refs\n" + "b" * 40 + " refs/heads/main\n")
        assert board_dumps.git_head(repo / "pkg") == "b" * 40
        worktree = tmp_path / "wt"
        worktree.mkdir()
        gitdir = repo / ".git" / "worktrees" / "wt"
        gitdir.mkdir(parents=True)
        (gitdir / "HEAD").write_text("c" * 40 + "\n")
        (gitdir / "commondir").write_text("../..\n")
        (worktree / ".git").write_text(f"gitdir: {gitdir}\n")
        assert board_dumps.git_head(worktree) == "c" * 40
        assert board_dumps.git_head(tmp_path / "nowhere") is None
