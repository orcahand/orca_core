"""The shipping check (hand_study.ship_check): a hand is SHIPPING READY only when its board holds its
identity, a valid calibrated store, the motor calibration of its file, and the ranges and map of its
newest successful measurement, whose newest check passes today's rules. Each check has a NOT READY
case; the board is read from a dump, a port (a fake link here) or the console (a fake GET)."""
import json
import os
import shutil
from pathlib import Path

import pytest
import yaml
from orca_core import board_store, board_store_link
from orca_core.board_store import BoardIdentity, RawSection

from hand_study import ship_check, start_from
from hand_study.ship_check import FAIL, HOLD, INFO, OK, Refused
from test_check_verdict import check

HAND = "ser-0001"
BID = "0123456789ABCDEF"
RIG = "rig-0"
M1, C1 = "20261201-100145", "20261201-102722"
CAL = {"calibrated": True, "wrist_calibrated": True, "sequence": 5, "calibrated_at": "2026-12-01T09:01:34Z",
       "motor_limits": {1: [0.125, 2.8125], 2: [1.875, 3.75]},
       "motor_travel_measured": {"index_abd": 42.71, "wrist": 120.5},
       "drive_current_measured": {"index_abd": {"flex": 175.2, "extend": 160.2},
                                  "wrist": {"flex": 120.0, "extend": 110.0}},
       "fingerprint": {"index_abd": "-7 extend,flex", "wrist": "+1 extend,flex"}}
IDENTITY = BoardIdentity(side="left", hw_version=211, config=1000, serial=HAND)


def ranges_doc(run, lo=-20.7, knot=0.4):
    return {"schema": 1, "measured_at": "2026-12-01T09:15:41Z",
            "source": f"camera rig {RIG}, run {run}, sessions s-{run}, calibration q{run}, hand model skin",
            "joint_roms": {"index_abd": [lo, 28.0], "wrist": [-65.7, 39.9]},
            "joint_map": {"format": 1, "kind": "coupled-hinge", "shape": "shape-0",
                          "knots": {"index_abd": knot, "wrist": 0.5}, "offsets": {"index_abd": -20.0, "wrist": -65.0},
                          "lin": {"index_abd": {"index_abd": 48.0, "wrist": 0.5}, "wrist": {"wrist": 105.0}},
                          "hinge": {"index_abd": {"index_abd": 1.5}}}}


class Rig:
    """An ORCA_HOME with the hand's folder and its runs on one rig, all written as the rig writes them."""

    def __init__(self, root: Path):
        self.home = root / "orca"
        self.hand = self.home / "hands" / HAND
        self.runs = self.home / "rigs" / RIG / "runs" / HAND
        self.hand.mkdir(parents=True)
        self.runs.mkdir(parents=True)
        self.write_yaml(self.hand / "hand.yaml", {"schema": 1, "id": HAND, "model": "orcahand-left",
                                                  "aliases": {"serial": [HAND], "board_id": [BID]}})
        self.write_yaml(self.hand / "calibration.yaml", {"schema": 1, **CAL})
        self.root = root

    @staticmethod
    def write_yaml(path: Path, doc):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(yaml.safe_dump(doc))

    @staticmethod
    def write_json(path: Path, doc):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(doc))

    def measurement(self, name=M1, ok=True, missing=(), accuracy="ok", cal=CAL, ranges=None, archive=True,
                    running=False):
        f = self.runs / name
        info = {"hand": HAND, "protocol": "night_quick", "tag": "t", "started": name, "runner_pid": os.getpid()}
        if not running:
            info.update(successful=ok, why=None if ok else "the run failed: aborted")
        self.write_yaml(f / "run.yaml", info)
        self.write_json(f / "night" / "t.json", {"steps": []})
        self.write_json(f / "night" / "t.state.json", {"state": "done"})
        recorded = [j for j in ("index_abd", "wrist") if j not in missing]
        self.write_json(f / "proposed" / "hardstops.json", {
            "stops": {j: {} for j in ("index_abd", "wrist")},
            "joint_ranges": {"recorded": recorded, "path": str(self.hand / "joint_ranges.yaml")}})
        self.write_yaml(f / "proposed" / "joint_ranges.yaml", ranges or ranges_doc(name))
        self.write_json(f / "proposed" / "accuracy.json", {"verdict": accuracy, "why": "held-out RMS 3.1° is over 3.0°"
                                                           if accuracy == "warn" else None})
        if archive:
            self.write_yaml(f / f"calib_q{name}" / "calibration.yaml", {"schema": 1, **cal})
        return f

    def check(self, name=C1, of=M1, ended=True, differs=(), ok=None, in_force="run", **over):
        f = self.runs / name
        info = {"hand": HAND, "protocol": "night_check", "tag": "t", "started": name,
                "check_of": f"/home/orca/orca_rig/rigs/{RIG}/runs/{HAND}/{of}"}
        res = {**check(**over), "differs": list(differs), "of": info["check_of"]}
        if ended:
            info.update(successful=ok if ok is not None else not differs, why=None)
        self.write_yaml(f / "run.yaml", info)
        self.write_json(f / "proposed" / "check.json", {**res, "ok": True})
        if in_force is not None:
            self.write_yaml(f / f"calib_c{name}" / "joint_ranges.yaml", ranges_doc(of) if in_force == "run" else in_force)
        return f

    def board(self, run=M1, cal=CAL, identity=IDENTITY, ranges="run", carry=(), calibrated=True, sequence=5):
        cal = {**cal, "calibrated": calibrated, "joint_to_motor_ratios": {1: 1.0, 2: 1.0}}
        doc = ranges_doc(run) if ranges == "run" else ranges
        return board_store.pack(cal, identity=identity, sequence=sequence, joint_ranges=doc, carry=carry)

    def dump(self, blob, name=f"{BID}.bin"):
        path = self.root / "dumps" / name
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(blob)
        return path

    def report(self, blob=None, accept_warning=False, **kw):
        reading = ship_check.read_dump(str(self.dump(blob if blob is not None else self.board())))
        return ship_check.evaluate(reading, self.home, accept_warning=accept_warning, **kw)


@pytest.fixture
def rig(tmp_path):
    r = Rig(tmp_path)
    r.measurement()
    r.check()
    return r


def item(report, title):
    return next(i for i in report.items if i.title == title)


def states(report):
    return {i.title: i.state for i in report.items if i.state != INFO}


def test_a_hand_whose_board_holds_its_newest_checked_measurement_is_shipping_ready(rig):
    report = rig.report()
    assert report.ready, report.text()
    assert set(states(report).values()) == {OK}
    text = report.text()
    assert text.rstrip().endswith("SHIPPING READY") and f"hand {HAND} (board {BID}, from its file name)" in text
    assert f"both staged by run {M1}" in text and "map (8 numbers" in text
    assert item(report, "Unknown sections").says == "none"


def test_sections_a_newer_writer_added_are_listed_never_failed(rig):
    report = rig.report(rig.board(carry=[RawSection(19, 1, b"later")]))
    assert report.ready
    assert item(report, "Unknown sections").says.startswith("section 19 (5 bytes, 1 records)")


# ---- 1. identity -------------------------------------------------------------------------------------


def test_a_board_without_a_serial_is_not_ready(rig):
    report = rig.report(rig.board(identity=BoardIdentity(side="left", hw_version=211)))
    assert not report.ready and item(report, "Identity").state == FAIL
    assert "no serial" in item(report, "Identity").says and "NOT READY" in report.text()


def test_another_board_id_is_refused_before_anything_is_checked(rig):
    with pytest.raises(Refused, match="not FEDCBA9876543210"):
        ship_check.read_dump(str(rig.dump(rig.board())), expect_bid="FEDCBA9876543210")
    with pytest.raises(Refused, match=r"\(board id not known\)"):
        ship_check.read_dump(str(rig.dump(rig.board(), name="store.bin")), expect_bid=BID)
    assert ship_check.read_dump(str(rig.dump(rig.board())), expect_bid=BID.lower()).board_id == BID
    assert ship_check.main(["--dump", str(rig.dump(rig.board())), "--expect-bid", "FEDCBA9876543210"]) == 2


def test_a_board_without_side_or_hardware_is_not_ready(rig):
    says = item(rig.report(rig.board(identity=BoardIdentity(serial=HAND))), "Identity").says
    assert "does not say which side it is" in says and "does not say its hardware version" in says


def test_a_board_id_the_hands_folder_never_saw_is_not_ready(rig):
    reading = ship_check.read_dump(str(rig.dump(rig.board(), name="FEDCBA9876543210.bin")), "FEDCBA9876543210")
    ident = item(ship_check.evaluate(reading, rig.home), "Identity")
    assert ident.state == FAIL and "board FEDCBA9876543210 is not one the hand's hand.yaml has seen" in ident.says


def test_a_hand_folder_whose_hand_is_not_the_boards_serial_is_not_ready(rig):
    other = rig.root / "other"
    other.mkdir()
    rig.write_yaml(other / "hand.yaml", {"schema": 1, "id": "ser-0002", "aliases": {"board_id": [BID]}})
    (other / "board.bin").write_bytes(rig.board())
    report = ship_check.evaluate(ship_check.read_dump(str(other / "board.bin")), rig.home)
    assert "the hand folder's hand is ser-0002, the store's serial ser-0001" in item(report, "Identity").says


@pytest.mark.parametrize("bid", ["", "0123", "XYZ456789ABCDEF0"])
def test_an_empty_or_malformed_expected_board_id_is_refused(rig, bid):
    with pytest.raises(Refused, match="is not a board id"):
        ship_check.read_dump(str(rig.dump(rig.board())), expect_bid=bid)
    assert ship_check.main(["--dump", str(rig.dump(rig.board())), "--expect-bid", bid]) == 2


# ---- 2. the store -------------------------------------------------------------------------------------


def test_a_store_whose_crc_does_not_match_is_not_ready(rig):
    blob = bytearray(rig.board())
    blob[-1] ^= 0xFF
    report = rig.report(bytes(blob))
    assert item(report, "Store").state == FAIL and "CRC" in item(report, "Store").says
    assert not report.ready


def test_a_store_without_its_calibrated_flag_is_not_ready(rig):
    report = rig.report(rig.board(calibrated=False))
    assert item(report, "Store").state == FAIL and "calibrated flag NOT set" in item(report, "Store").says


# ---- 3. the motor calibration ---------------------------------------------------------------------------


def test_a_motor_calibration_other_than_the_hands_file_is_not_ready(rig):
    other = {**CAL, "fingerprint": {**CAL["fingerprint"], "wrist": "+2 extend,flex"}}
    report = rig.report(rig.board(cal=other))
    motor = item(report, "Motor calibration")
    assert motor.state == FAIL and motor.says.endswith("they differ in fingerprints")
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **CAL, "sequence": 6})
    assert "they differ in stamp" in item(rig.report(), "Motor calibration").says


def test_a_board_missing_a_motor_section_is_not_ready(rig):
    report = rig.report(rig.board(cal={k: v for k, v in CAL.items() if k != "fingerprint"}))
    assert item(report, "Motor calibration").says == "the board lacks: joint fingerprints (section 15)"


@pytest.mark.parametrize("key, label", [("motor_travel_measured", "travel (section 5)"),
                                        ("drive_current_measured", "drive currents (section 8)")])
def test_travel_and_drive_currents_are_required_even_when_the_file_lacks_them_too(rig, key, label):
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **{k: v for k, v in CAL.items() if k != key}})
    report = rig.report(rig.board(cal={k: v for k, v in CAL.items() if k != key}))
    assert item(report, "Motor calibration").says == f"the board lacks: {label}" and not report.ready


CANNOT_HOLD = "the board cannot hold all of the hand's calibration.yaml: "


@pytest.mark.parametrize("key, value, lost", [
    ("motor_limits", {**CAL["motor_limits"], 3: [None, None]}, "motor limits of motor 3 ([null, null])"),
    ("drive_current_measured", {**CAL["drive_current_measured"], "thumb_cmc": {"flex": 150.0}},
     'drive currents of thumb_cmc ({"flex": 150.0})'),
    ("joint_encoder_calibration", {"index_abd": {"enc_at_anchor_count": 812}, "wrist": {"enc_at_anchor_count": None}},
     'encoder anchors of wrist ({"enc_at_anchor_count": null})'),
    ("motor_travel_measured", {**CAL["motor_travel_measured"], "thumb_cmc": None}, "travel of thumb_cmc (null)"),
])
def test_a_calibration_the_board_cannot_hold_whole_is_not_ready_and_goes_to_diego(rig, key, value, lost):
    """What board_store.pack leaves out (a motor without both limits, a drive current of one direction, an
    anchor without its count, a travel without a value) is named; a board write cannot fix it."""
    cal = {**CAL, key: value}                            # calibrated is set, as in CAL
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal})
    report = rig.report(rig.board(cal=cal))
    motor = item(report, "Motor calibration")
    assert motor.state == FAIL and not report.ready
    assert motor.says == f"{CANNOT_HOLD}a board write leaves out or changes {lost}"
    assert motor.todo == "Tell Diego. Write to board cannot fix this: the board has no place for it as it is."


def test_a_one_direction_current_in_the_file_is_not_ready_even_with_both_on_the_board(rig):
    cal = {**CAL, "drive_current_measured": {**CAL["drive_current_measured"], "thumb_cmc": {"flex": 150.0}}}
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal})
    board = {**cal, "drive_current_measured": {**cal["drive_current_measured"], "thumb_cmc": {"flex": 150.0, "extend": 90.0}}}
    motor = item(rig.report(rig.board(cal=board)), "Motor calibration")
    assert motor.state == FAIL and motor.says.startswith(CANNOT_HOLD) and "drive currents of thumb_cmc" in motor.says


def test_a_calibration_a_board_write_refuses_or_that_is_not_a_mapping_goes_to_diego(rig):
    for cal, says in (({**CAL, "motor_limits": {300: [0.1, 2.0]}}, "a board write refuses it (motor ID 300 is outside 0-255)"),
                      ({**CAL, "fingerprint": ["-7 extend,flex"]}, "its fingerprints are a list, not a mapping")):
        rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal})
        motor = item(rig.report(), "Motor calibration")
        assert motor.state == FAIL and motor.says == CANNOT_HOLD + says and motor.todo.startswith("Tell Diego.")


def test_a_null_limit_motor_with_the_flag_set_is_not_ready_and_the_routines_own_flag_fails_the_store(rig):
    """calibration_routine sets calibrated only when every motor has both limits; a file that says calibrated
    with a motor without them would otherwise ship a motor the board knows nothing about."""
    cal = {**CAL, "motor_limits": {**CAL["motor_limits"], 3: [None, None]}}
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal})
    report = rig.report(rig.board(cal=cal))
    assert not report.ready and item(report, "Motor calibration").says.startswith(CANNOT_HOLD)
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal, "calibrated": False})
    report = rig.report(rig.board(cal=cal, calibrated=False))
    assert not report.ready and item(report, "Store").state == FAIL


@pytest.mark.parametrize("board_calibrated", [False, True])
def test_an_interrupted_calibration_is_not_ready_and_says_to_run_the_chain_again(rig, board_calibrated):
    """A calibration run that stopped leaves its file marked in_progress, often with a motor without its
    limits: the assembler runs the chain again (it calibrates the motors and writes the board), and asks
    for help only when it stops again."""
    cal = {**CAL, "calibrated": False, "in_progress": True, "motor_limits": {**CAL["motor_limits"], 2: [None, None]}}
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **cal})
    report = rig.report(rig.board(cal=CAL if board_calibrated else cal, calibrated=board_calibrated))
    motor = item(report, "Motor calibration")
    assert motor.state == FAIL and not report.ready
    assert motor.says == "the hand's calibration.yaml holds calibration 5 of 2026-12-01T09:01:34Z, which stopped before it finished"
    assert motor.todo == ("Run the whole chain again (Start measuring): it calibrates the motors and writes the board. "
                          f"If the calibration stops again, {ship_check.TELL_DIEGO[0].lower()}{ship_check.TELL_DIEGO[1:]}")
    assert not motor.says.startswith(CANNOT_HOLD) and "Write to board cannot fix this" not in motor.todo
    assert (item(report, "Store").state == OK) == board_calibrated


def test_a_board_that_lacks_what_the_file_holds_still_differs_and_a_write_settles_it(rig):
    good = {**CAL, "motor_limits": {**CAL["motor_limits"], 3: [0.5, 2.5]},
            "drive_current_measured": {**CAL["drive_current_measured"], "thumb_cmc": {"flex": 150.0, "extend": 90.0}}}
    rig.write_yaml(rig.hand / "calibration.yaml", {"schema": 1, **good})
    stale = {**good, "motor_limits": {**good["motor_limits"], 3: [None, None]}}
    motor = item(rig.report(rig.board(cal=stale)), "Motor calibration")
    assert motor.state == FAIL and motor.says.endswith("they differ in motor limits") and "Run Write to board" in motor.todo
    one_way = {**good, "drive_current_measured": {**good["drive_current_measured"], "thumb_cmc": {"flex": 150.0}}}
    motor = item(rig.report(rig.board(cal=one_way)), "Motor calibration")
    assert motor.state == FAIL and motor.says.endswith("they differ in drive currents")
    assert item(rig.report(rig.board(cal=good)), "Motor calibration").state == OK


def test_without_the_hands_calibration_file_the_motor_calibration_cannot_pass(rig):
    (rig.hand / "calibration.yaml").unlink()
    motor = item(rig.report(), "Motor calibration")
    assert motor.state == FAIL and "not on this computer" in motor.says and "--hand-dir" in motor.todo


# ---- 4. sections 16 and 18 ------------------------------------------------------------------------------


def test_a_board_without_a_joint_map_is_not_ready(rig):
    doc = {k: v for k, v in ranges_doc(M1).items() if k != "joint_map"}
    report = rig.report(rig.board(ranges=doc))
    assert item(report, "Ranges and map").says == "the board holds ranges of 2 joints but no joint map (section 18)"
    assert item(rig.report(rig.board(ranges=None)), "Ranges and map").says.startswith("the board holds no measured")


def test_a_map_the_run_did_not_measure_with_those_ranges_is_not_ready(rig):
    report = rig.report(rig.board(ranges=ranges_doc(M1, knot=0.41)))
    assert item(report, "Ranges and map").says == f"the board's joint map is not the one run {M1} measured with these ranges"
    report = rig.report(rig.board(ranges=ranges_doc(M1, lo=-21.0)))
    assert item(report, "Ranges and map").says == f"the board's ranges are not the ones run {M1} staged"


def test_ranges_not_measured_on_the_rig_are_not_ready(rig):
    doc = {**ranges_doc(M1), "source": "overnight candidate"}
    assert "not measured by a run on the camera rig" in item(rig.report(rig.board(ranges=doc)), "Ranges and map").says


def test_a_board_run_not_on_this_computer_or_without_its_staged_file_is_not_ready(rig):
    gone = item(rig.report(rig.board(run="20261101-000000")), "Ranges and map")
    assert gone.says == "the board's ranges come from run 20261101-000000, which is not on this computer"
    (rig.runs / M1 / "proposed" / "joint_ranges.yaml").unlink()
    staged = item(rig.report(), "Ranges and map")
    assert staged.state == FAIL and staged.says == f"run {M1} holds no staged joint_ranges.yaml to compare the board with"


# ---- 5. the newest successful measurement and its check ------------------------------------------------


def test_a_board_holding_an_older_measurement_than_the_newest_successful_one_is_not_ready(rig):
    rig.measurement("20261202-090000")
    rig.check("20261202-093000", of="20261202-090000")
    report = rig.report()
    m = item(report, "Measurement")
    assert m.state == FAIL and m.says.endswith(
        f"the board holds the ranges of run {M1} (its newest check {C1} passes today's rules (commanded error 2.40°, "
        "12 of 12 poses)), but the newest successful measurement is 20261202-090000")


def test_a_later_measurement_that_failed_leaves_the_board_ready_and_is_said(rig):
    rig.measurement("20261202-090000", ok=False)
    report = rig.report()
    assert report.ready
    assert item(report, "Later measurements").says == (f"1 after {M1} did not succeed; the newest, 20261202-090000: "
                                                       "the run failed: aborted")


def test_a_measurement_with_joints_left_unmeasured_sets_the_hand_aside(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement(missing=["wrist"])
    rig.check()
    m = item(rig.report(), "Measurement")
    assert m.state == FAIL and "1 joint(s) were not measured (wrist)" in m.says and m.todo.startswith("Set this hand aside")


def test_a_map_measured_with_another_motor_calibration_is_not_ready(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement(cal={**CAL, "sequence": 4, "calibrated_at": "2026-11-30T09:00:00Z"})
    rig.check()
    m = item(rig.report(), "Measurement")
    assert m.state == FAIL and "measured with calibration 4 of 2026-11-30T09:00:00Z, the board holds 5" in m.says


def test_a_measurement_without_its_calibration_archive_is_not_ready(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement(archive=False)
    rig.check()
    m = item(rig.report(), "Measurement")
    assert m.state == FAIL and f"calib_q{M1}/calibration.yaml) is missing" in m.says and m.todo == "Tell Diego."


def test_a_later_measurement_still_running_holds_the_hand(rig):
    rig.measurement("20261202-090000", running=True)            # its runner is this live process
    report = rig.report()
    assert item(report, "Later measurement").state == HOLD and not report.ready
    assert item(report, "Later measurements").says.startswith(f"1 after {M1} did not succeed; the newest, 20261202-090000")


def test_a_measurement_accepted_with_a_warning_holds_the_hand_for_diego(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement(accuracy="warn")
    rig.check()
    report = rig.report()
    assert item(report, "Measurement").state == HOLD and not report.ready
    assert rig.report(accept_warning=True).ready


def test_no_successful_measurement_is_not_ready(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement(ok=False)
    report = rig.report()
    assert item(report, "Measurement").says.startswith("no successful measurement of this hand in the records")
    assert item(report, "Check").state == FAIL


def test_a_measurement_without_a_check_is_not_ready(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement()
    check_item = item(rig.report(), "Check")
    assert check_item.state == FAIL and check_item.says == f"measurement {M1} has no camera check"


def test_a_check_that_fails_todays_rules_is_not_ready_even_when_it_passed_its_own(rig):
    rig.check("20261201-110000", thumb_dip=4.0)        # 1.5 + its 2.0 margin today: over; passed 9.9 then
    c = item(rig.report(), "Check")
    assert c.state == FAIL and c.says.startswith("its newest check 20261201-110000 fails today's rules: thumb_dip 4.0°")
    assert c.todo.startswith("Re-measure the hand")


def test_a_check_with_a_high_motor_error_sets_the_hand_aside(rig):
    rig.check("20261201-110000", short=3.6)
    c = item(rig.report(), "Check")
    assert c.state == FAIL and c.todo.startswith("Set this hand aside") and "motor error 3.60°" in c.says


def test_a_check_with_other_ranges_in_force_says_nothing_and_is_not_ready(rig):
    rig.check("20261201-110000", differs=["wrist"])
    c = item(rig.report(), "Check")
    assert c.state == FAIL and "ran with other ranges in force than the measurement's (wrist)" in c.says
    assert "Reconnect" in c.todo


def test_a_check_with_another_map_in_force_says_nothing_and_is_not_ready(rig):
    rig.check("20261201-110000", in_force=ranges_doc(M1, knot=0.45))
    c = item(rig.report(), "Check")
    assert c.state == FAIL and "ran with another joint map in force than the measurement's" in c.says
    rig.check("20261201-120000", in_force=None)
    assert "has no record of the ranges and map it ran with" in item(rig.report(), "Check").says


def test_a_check_that_ended_without_its_numbers_or_failed_otherwise_is_not_ready(rig):
    f = rig.check("20261201-110000", ok=False)
    rig.write_yaml(f / "run.yaml", {**yaml.safe_load((f / "run.yaml").read_text()), "why": "the run failed: aborted"})
    assert item(rig.report(), "Check").says == "its newest check 20261201-110000 failed: the run failed: aborted"
    (f / "proposed" / "check.json").unlink()
    assert "ended without its numbers: the run failed: aborted" in item(rig.report(), "Check").says


def test_a_hand_an_earlier_check_set_aside_is_held_even_after_a_passing_check(rig):
    rig.check("20261201-110000", short=3.6)
    rig.check("20261201-120000")
    c = item(rig.report(accept_warning=True), "Check")
    assert c.state == HOLD and "an earlier check of it, 20261201-110000, set the hand aside" in c.says


def test_a_commanded_error_over_4_9_sets_the_hand_aside_as_todays_rules_say(rig):
    """Today's rules (Diego, 4 Dec): a commanded error over 4.9 deg is no map failure, the hand is set
    aside; the to-do names the commanded error, not the motor error."""
    rig.check("20261201-110000", steer=5.0)
    c = item(rig.report(), "Check")
    assert c.state == FAIL and "commanded error 5.00° is over 4.9°" in c.says
    assert c.todo == ("Set this hand aside and tell Diego: the commanded error is over its limit, and measuring "
                      "again does not fix it.")
    rig.check("20261201-120000")
    c = item(rig.report(accept_warning=True), "Check")
    assert c.state == HOLD and c.says.endswith("an earlier check of it, 20261201-110000, set the hand aside (the "
                                               "commanded error is over its limit)")


def test_a_check_of_an_earlier_measurement_that_set_the_hand_aside_holds_it_until_diego_lifts_it(tmp_path):
    """Set aside is about the hand (tendons, backlash, a motor), not its map: a re-measure after it does not
    clear it, though it calibrates the motors again (every chain run does); Diego lifts it by name."""
    rig = Rig(tmp_path)
    rig.measurement("20261130-100000")
    aside = rig.check("20261130-110000", of="20261130-100000", short=3.6)
    rig.measurement()
    rig.check()
    c = item(rig.report(accept_warning=True), "Check")
    assert c.state == HOLD and c.says == (f"its newest check {C1} passes, but check 20261130-110000 (of 20261130-100000) "
                                          "set the hand aside (the motor error is high): a re-measure does not lift that")
    assert c.todo.endswith("--accept-set-aside 20261130-110000.")
    rig.write_yaml(aside / "calib_c20261130-110000" / "calibration.yaml", {**CAL, "sequence": 4})
    assert not rig.report().ready                       # recalibrated since (every chain run does): still held
    assert rig.report(accept_set_aside=[aside.name]).ready
    args = ["--dump", str(rig.dump(rig.board())), "--orca-home", str(rig.home), "--accept-set-aside", aside.name]
    assert ship_check.main(args) == 0


def test_two_maps_failed_one_after_another_hold_the_hand_as_the_console_sets_it_aside(tmp_path):
    """start_from.FAILED_IN_A_ROW_SET_ASIDE: P1 failed for its map, its re-measure P2 failed too; a third
    measurement that passes does not lift the set-aside."""
    rig = Rig(tmp_path)
    rig.measurement("20261130-100000")
    rig.check("20261130-110000", of="20261130-100000", thumb_dip=4.0)
    p2 = rig.measurement("20261130-120000")
    rig.write_yaml(p2 / "run.yaml", {**yaml.safe_load((p2 / "run.yaml").read_text()),
                                     "start_from": {"kind": "defaults", "failed": str(rig.runs / "20261130-100000")}})
    rig.check("20261130-130000", of="20261130-120000", thumb_dip=4.0)
    rig.measurement()
    rig.write_yaml(rig.runs / M1 / f"calib_q{M1}" / "hand_map.yaml", {"joint_ranges": "model"})   # from the root
    rig.check()
    report = rig.report()
    s = item(report, "Set aside")
    assert s.state == HOLD and not report.ready and item(report, "Check").state == OK
    assert s.says.startswith("maps 20261130-100000, 20261130-120000 failed their checks for the map one after another")
    assert rig.report(accept_set_aside=["20261130-120000"]).ready
    p2.joinpath("run.yaml").write_text(yaml.safe_dump({**yaml.safe_load((p2 / "run.yaml").read_text()), "start_from": None}))
    assert not any(i.title == "Set aside" for i in rig.report().items)      # not a re-measure: no run of failures


def _remeasure(rig, run, failed=None):
    """`run` re-measured from the defaults, its run.yaml naming the map whose failed check it re-measured (or not)."""
    start = {"kind": "defaults", **({"failed": str(rig.runs / failed)} if failed else {})}
    rig.write_yaml(rig.runs / run / "run.yaml", {**yaml.safe_load((rig.runs / run / "run.yaml").read_text()),
                                                 "start_from": start})


def _passes_from_the_model(rig):
    rig.measurement()
    rig.write_yaml(rig.runs / M1 / f"calib_q{M1}" / "hand_map.yaml", {"joint_ranges": "model"})
    rig.check()


def test_a_re_measure_record_without_its_failed_map_steps_back_as_the_console_counts(tmp_path, monkeypatch):
    """Without `failed`, a re-measure follows the map checked before it, as start_from.failed_in_a_row takes it:
    by newest check, and never a map whose checks all ran with other ranges in force (differs)."""
    from hand_study import start_from
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    rig.measurement("20261130-100000")
    rig.check("20261130-110000", of="20261130-100000", thumb_dip=4.0)
    rig.measurement("20261130-120000")
    rig.check("20261130-130000", of="20261130-120000", differs=("index_abd",))
    rig.measurement("20261130-140000")
    _remeasure(rig, "20261130-140000")
    rig.check("20261130-150000", of="20261130-140000", thumb_dip=4.0)
    assert start_from.failed_in_a_row(HAND, RIG) == 2                     # the console sets the hand aside here
    _passes_from_the_model(rig)
    s = item(rig.report(), "Set aside")
    assert s.state == HOLD and s.says.startswith("maps 20261130-100000, 20261130-140000 failed their checks")
    assert s.todo.endswith("--accept-set-aside 20261130-140000.")


def test_naming_the_newest_failed_map_lifts_its_whole_run_of_failures(tmp_path):
    rig = Rig(tmp_path)
    prev = None
    for m, c in (("20261130-100000", "20261130-110000"), ("20261130-120000", "20261130-130000"),
                 ("20261130-140000", "20261130-150000")):
        rig.measurement(m)
        if prev:
            _remeasure(rig, m, failed=prev)
        rig.check(c, of=m, thumb_dip=4.0)
        prev = m
    _passes_from_the_model(rig)
    s = item(rig.report(), "Set aside")
    assert s.says.startswith("maps 20261130-100000, 20261130-120000, 20261130-140000 failed")
    assert s.todo.endswith("--accept-set-aside 20261130-140000.")
    assert rig.report(accept_set_aside=["20261130-140000"]).ready
    held = item(rig.report(accept_set_aside=["20261130-120000"]), "Set aside")     # not the newest: still held
    assert held.state == HOLD and held.todo.endswith("--accept-set-aside 20261130-140000.")


def _fails(rig, measured, check, failed=None, remeasure=False):
    """`measured` measured (a re-measure when `remeasure`, naming `failed` or not) and checked by `check`, which
    fails for its map."""
    rig.measurement(measured)
    if remeasure:
        _remeasure(rig, measured, failed=failed)
    rig.check(check, of=measured, thumb_dip=4.0)


def test_two_re_measures_of_one_failed_map_each_need_their_own_lift(tmp_path):
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")
    _fails(rig, "20261130-120000", "20261130-130000", failed="20261130-100000", remeasure=True)
    _fails(rig, "20261130-140000", "20261130-150000", failed="20261130-100000", remeasure=True)
    _passes_from_the_model(rig)
    assert item(rig.report(), "Set aside").todo.endswith("--accept-set-aside 20261130-140000.")
    s = item(rig.report(accept_set_aside=["20261130-140000"]), "Set aside")
    assert s.says.startswith("maps 20261130-100000, 20261130-120000 failed")
    assert s.todo.endswith("--accept-set-aside 20261130-120000.")
    assert rig.report(accept_set_aside=["20261130-140000", "20261130-120000"]).ready


def test_a_new_failure_on_top_of_a_lifted_run_holds_the_hand_again(tmp_path):
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")
    _fails(rig, "20261130-120000", "20261130-130000", failed="20261130-100000", remeasure=True)
    _fails(rig, "20261130-140000", "20261130-150000", failed="20261130-120000", remeasure=True)
    _passes_from_the_model(rig)
    assert rig.report(accept_set_aside=["20261130-140000"]).ready
    _fails(rig, "20261130-160000", "20261130-170000", failed="20261130-140000", remeasure=True)
    s = item(rig.report(accept_set_aside=["20261130-140000"]), "Set aside")
    assert s.state == HOLD and s.says.startswith("maps 20261130-100000, 20261130-120000, 20261130-140000, "
                                                 "20261130-160000 failed")
    assert s.todo.endswith("--accept-set-aside 20261130-160000.")


def test_the_console_and_the_shipping_check_count_alike_through_a_map_checked_with_other_ranges(tmp_path, monkeypatch):
    from hand_study import start_from
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    _fails(rig, "20261130-100000", "20261130-110000")
    rig.measurement("20261130-120000")
    rig.check("20261130-130000", of="20261130-120000", differs=("index_abd",))
    _fails(rig, "20261130-140000", "20261130-150000", remeasure=True)
    assert start_from.failed_in_a_row(HAND, RIG) == 2
    s = item(rig.report(), "Set aside")                     # no passing map yet: held all the same
    assert s.state == HOLD and s.todo.endswith("--accept-set-aside 20261130-140000.")


@pytest.mark.parametrize("differs", [(), ("thumb_dip",)])
def test_a_later_check_of_an_older_failed_map_does_not_undo_a_set_aside_the_console_made(tmp_path, monkeypatch,
                                                                                          differs):
    """P7 failed for its map, then P8, a re-measure whose record names no failed map: the console counted two in
    a row. P7 checked again, with its own ranges in force or P8's (differs), still leaves the hand set aside."""
    from hand_study import start_from
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    _fails(rig, "20261130-100000", "20261130-110000")
    _fails(rig, "20261130-120000", "20261130-130000", remeasure=True)
    assert start_from.failed_in_a_row(HAND, RIG) == 2
    rig.check("20261130-140000", of="20261130-100000", differs=differs, thumb_dip=4.0)
    assert start_from.failed_in_a_row(HAND, RIG) == (2 if differs else 1)        # by newest check, P7 is first now
    _passes_from_the_model(rig)
    report = rig.report()
    s = item(report, "Set aside")
    assert not report.ready and s.state == HOLD
    assert s.says.startswith("maps 20261130-100000, 20261130-120000 failed")
    assert s.todo.endswith("--accept-set-aside 20261130-120000.")
    assert rig.report(accept_set_aside=["20261130-120000"]).ready


def test_a_set_aside_the_console_made_holds_after_its_newest_map_passes_a_check_again(tmp_path):
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")
    _fails(rig, "20261130-120000", "20261130-130000", failed="20261130-100000", remeasure=True)
    rig.check("20261130-140000", of="20261130-120000")                  # passes: the maps now count one in a row
    _passes_from_the_model(rig)
    s = item(rig.report(), "Set aside")
    assert s.state == HOLD and s.says == ("maps 20261130-100000, 20261130-120000 failed their checks for the map one "
                                          "after another through re-measures: the hand was set aside when check "
                                          "20261130-130000 ended")
    assert rig.report(accept_set_aside=["20261130-120000"]).ready


def test_lifting_a_run_of_failures_leaves_an_earlier_set_aside_with_a_map_outside_it(tmp_path):
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")                         # X
    _fails(rig, "20261130-120000", "20261130-130000", remeasure=True)          # B after X: set aside
    rig.check("20261130-140000", of="20261130-100000")                         # X passes when checked again
    _fails(rig, "20261130-150000", "20261130-160000", failed="20261130-120000", remeasure=True)   # C after B
    _passes_from_the_model(rig)
    assert item(rig.report(), "Set aside").todo.endswith("--accept-set-aside 20261130-150000.")
    s = item(rig.report(accept_set_aside=["20261130-150000"]), "Set aside")
    assert s.says.startswith("maps 20261130-100000, 20261130-120000 failed") and s.says.endswith("20261130-130000 ended")
    assert rig.report(accept_set_aside=["20261130-150000", "20261130-120000"]).ready


def test_stepping_back_by_measurement_name_still_holds_where_the_newest_check_order_counts_one(tmp_path, monkeypatch):
    """P8, a re-measure whose record names no failed map, fails after P7 did; P5 was checked again between them,
    so by newest check the map before P8 is P5, which passes. By name it is P7: the hand is held."""
    from hand_study import start_from
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    rig.measurement("20261130-080000")
    rig.check("20261130-090000", of="20261130-080000")
    _fails(rig, "20261130-100000", "20261130-110000")
    rig.check("20261130-115000", of="20261130-080000")
    _fails(rig, "20261130-120000", "20261130-130000", remeasure=True)
    assert start_from.failed_in_a_row(HAND, RIG) == 1
    _passes_from_the_model(rig)
    s = item(rig.report(), "Set aside")
    assert s.state == HOLD and s.says.startswith("maps 20261130-100000, 20261130-120000 failed")
    assert s.says.endswith("the hand was set aside")


def test_the_consoles_count_is_taken_over_its_own_rigs_runs(tmp_path):
    """Another rig's map checked between P7 and P8 comes between them over every rig's runs; the console of
    P7's and P8's rig counted only its own and set the hand aside."""
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")
    here, rig.runs = rig.runs, rig.home / "rigs" / "rig-1" / "runs" / HAND
    rig.measurement("20261130-112000")
    rig.check("20261130-114000", of="20261130-112000")
    rig.runs = here
    _fails(rig, "20261130-120000", "20261130-130000", remeasure=True)
    _passes_from_the_model(rig)
    s = item(rig.report(), "Set aside")
    assert s.state == HOLD and s.says.endswith("set aside when check 20261130-130000 ended")


def _split_set_aside(tmp_path, rigs=None):
    """The console set the hand aside when check 130000 ended (P7 failed, then P8, a re-measure whose record
    names no failed map); P7 later passes a check and a new map passes. `rigs`: the rig each run's run.yaml
    names (run name -> rig id; others name none). The --runs copy holds only P7 and its two checks."""
    rig = Rig(tmp_path)
    _fails(rig, "20261130-100000", "20261130-110000")
    _fails(rig, "20261130-120000", "20261130-130000", remeasure=True)
    rig.check("20261130-140000", of="20261130-100000")
    _passes_from_the_model(rig)
    for run, rig_id in (rigs or {}).items():
        f = rig.runs / run / "run.yaml"
        rig.write_yaml(f, {**yaml.safe_load(f.read_text()), "rig": rig_id})
    copy = tmp_path / "copy" / HAND
    for run in ("20261130-100000", "20261130-110000", "20261130-140000"):
        shutil.copytree(rig.runs / run, copy / run)
    return rig, copy


@pytest.mark.parametrize("named", [False, True])
def test_one_rigs_runs_split_between_a_runs_copy_and_the_rig_still_hold_the_set_aside(tmp_path, named):
    """find_runs takes P7 and its checks from the --runs copy and the rest from the rig's folder: the console
    counted them all as one rig's, so the copy must not split its count in two."""
    runs = ("20261130-100000", "20261130-110000", "20261130-120000", "20261130-130000", "20261130-140000", M1, C1)
    rig, copy = _split_set_aside(tmp_path, {r: RIG for r in runs} if named else None)
    whole = item(rig.report(), "Set aside")
    assert whole.state == HOLD and whole.says.endswith("set aside when check 20261130-130000 ended")
    split = rig.report(runs=[copy.parent])
    assert all(r.parent == copy for r in ship_check.find_runs(HAND, rig.home, [copy.parent])[0]
               if r.name in ("20261130-100000", "20261130-110000", "20261130-140000"))
    s = item(split, "Set aside")
    assert s.state == HOLD and s.says == whole.says and not split.ready
    assert rig.report(runs=[copy.parent], accept_set_aside=["20261130-120000"]).ready


def test_a_split_rigs_count_is_not_broken_by_another_rigs_map_in_the_same_runs_copy(tmp_path):
    """Runs that name their rig are counted by it: another rig's map that passed between P7 and P8, in the same
    --runs copy as P7, is not the console's, and the set-aside still holds."""
    names = ("20261130-100000", "20261130-110000", "20261130-120000", "20261130-130000", "20261130-140000", M1, C1)
    rig, copy = _split_set_aside(tmp_path, {r: RIG for r in names})
    here, rig.runs = rig.runs, tmp_path / "copy" / HAND
    rig.measurement("20261130-112000")
    rig.check("20261130-114000", of="20261130-112000")
    for run in ("20261130-112000", "20261130-114000"):
        f = rig.runs / run / "run.yaml"
        rig.write_yaml(f, {**yaml.safe_load(f.read_text()), "rig": "rig-1"})
    rig.runs = here
    s = item(rig.report(runs=[copy.parent]), "Set aside")
    assert s.state == HOLD and s.says.endswith("set aside when check 20261130-130000 ended")


P7, P7C, Q, QC, P8, P8C = ("20261130-100000", "20261130-110000", "20261130-112000", "20261130-114000",
                           "20261130-120000", "20261130-130000")


def _name_rig(rig, run, rig_id):
    """`run`'s run.yaml (in rig.runs) names `rig_id`, or no rig (None)."""
    f = rig.runs / run / "run.yaml"
    doc = yaml.safe_load(f.read_text())
    doc.pop("rig", None)
    rig.write_yaml(f, {**doc, **({"rig": rig_id} if rig_id else {})})


def _set_aside_with_another_map_between(tmp_path, monkeypatch, where):
    """The console of RIG set the hand aside (P7 failed for its map, then P8, a re-measure naming no failed
    map). Q, a map that passed between them, names no rig in its run.yaml: in rig-1's folder ("rig-1"), or
    with P7 and its check, which name no rig either, in a --runs copy ("copy"). Returns the rig and the
    --runs list."""
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    _fails(rig, P7, P7C)
    _fails(rig, P8, P8C, remeasure=True)
    for r in (P8, P8C) if where == "copy" else (P7, P7C, P8, P8C):
        _name_rig(rig, r, RIG)
    assert start_from.failed_in_a_row(HAND, RIG) == 2
    copy = tmp_path / "copy" / HAND
    here, rig.runs = rig.runs, rig.home / "rigs" / "rig-1" / "runs" / HAND if where == "rig-1" else copy
    rig.measurement(Q)
    rig.check(QC, of=Q)
    rig.runs = here
    _passes_from_the_model(rig)
    for r in (M1, C1):
        _name_rig(rig, r, RIG)
    for r in (P7, P7C):
        shutil.copytree(rig.runs / r, copy / r)
    return rig, [copy.parent]


@pytest.mark.parametrize("where", ["rig-1", "copy"])
def test_a_map_naming_no_rig_between_two_failures_does_not_undo_the_consoles_set_aside(tmp_path, monkeypatch, where):
    """A passing map between two failures ends start_from.failed_row's walk, so a run naming no rig is tried
    both in and out of each rig's runs. In rig-1's folder it is rig-1's (the folder tells); in a --runs
    copy with P7, which names no rig either, only P7 with RIG's runs, without Q, finds the console's count."""
    rig, runs = _set_aside_with_another_map_between(tmp_path, monkeypatch, where)
    for kw in ({}, {"runs": runs}):                          # without the copy, Q is not found in the "copy" case
        report = rig.report(**kw)
        s = item(report, "Set aside")
        assert s.state == HOLD and not report.ready and s.says.startswith(f"maps {P7}, {P8} failed their checks")
    assert s.says.endswith(f"set aside when check {P8C} ended")         # with the copy: the console's count only


def test_too_many_runs_naming_no_rig_hold_the_hand_when_maps_failed(tmp_path, monkeypatch):
    """When the runs without a rig are too many to try in every combination, a hand with enough failed maps
    is held: which console counted them cannot be told. Diego lifts it by naming the newest failed map."""
    rig, runs = _set_aside_with_another_map_between(tmp_path, monkeypatch, "copy")
    monkeypatch.setattr(ship_check, "MAX_UNKNOWN_RIG_UNITS", 1)
    report = rig.report(runs=runs)
    s = item(report, "Set aside")
    assert s.state == HOLD and not report.ready
    assert s.says == (f"2 maps failed their checks for the map, and 4 runs ({P7}, {P7C}, {Q}, {QC}) name no rig and "
                      "are not in a rig's folder: which console counted them cannot be told, so a set-aside cannot be "
                      "ruled out")
    assert s.todo.endswith(f"--accept-set-aside {P8}.")
    assert rig.report(runs=runs, accept_set_aside=[P8]).ready


@pytest.mark.parametrize("shaped", [True, False])
def test_a_runs_copy_shaped_like_another_rigs_folder_does_not_give_its_runs_that_rig(tmp_path, monkeypatch, shaped):
    """Only a real rig folder, <orca home>/rigs/<rig>/runs/<hand>, tells the rig of a run that names none. P7
    and its check, naming no rig, moved from RIG's folder to a --runs copy under backup/rigs/rig-1/runs/<hand>
    (or plain backup/<hand>), are still tried with RIG's runs, and the console's set-aside holds."""
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    _fails(rig, P7, P7C)
    _fails(rig, P8, P8C, remeasure=True)
    assert start_from.failed_in_a_row(HAND, RIG) == 2
    here, rig.runs = rig.runs, rig.home / "rigs" / "rig-1" / "runs" / HAND
    rig.measurement(Q)
    rig.check(QC, of=Q)                                       # Q names no rig: rig-1's by its real folder
    rig.runs = here
    _passes_from_the_model(rig)
    for r in (P8, P8C, M1, C1):
        _name_rig(rig, r, RIG)
    copy = tmp_path / "backup" / ("rigs/rig-1/runs" if shaped else "") / HAND
    for r in (P7, P7C):
        shutil.copytree(rig.runs / r, copy / r)
        shutil.rmtree(rig.runs / r)
    report = rig.report(runs=[copy.parent])
    s = item(report, "Set aside")
    assert s.state == HOLD and not report.ready and s.says.startswith(f"maps {P7}, {P8} failed their checks")
    assert ship_check._rigs_of(copy / P7, rig.home / "rigs") == frozenset()
    assert ship_check._rigs_of(rig.home / "rigs" / "rig-1" / "runs" / HAND / Q, rig.home / "rigs") == {"rig-1"}


def _stale_copy(tmp_path, monkeypatch):
    """The console set the hand aside at P8's check; a --runs copy of that check was taken while it ran."""
    rig = Rig(tmp_path)
    monkeypatch.setenv("ORCA_HOME", str(rig.home))
    _fails(rig, P7, P7C)
    _fails(rig, P8, P8C, remeasure=True)
    _passes_from_the_model(rig)
    for r in (P7, P7C, P8, P8C, M1, C1):
        _name_rig(rig, r, RIG)
    assert item(rig.report(), "Set aside").state == HOLD
    copy = tmp_path / "copy" / HAND
    shutil.copytree(rig.runs / P8C, copy / P8C)
    f = copy / P8C / "run.yaml"
    f.write_text(yaml.safe_dump({k: v for k, v in yaml.safe_load(f.read_text()).items() if k not in ("successful", "why")}))
    return rig, copy


def test_a_runs_copy_taken_before_a_check_ended_does_not_hide_its_failure(tmp_path, monkeypatch):
    """A run found in several places is read from the first that has ended: the copy taken while P8's check
    ran says nothing the ended one does not."""
    rig, copy = _stale_copy(tmp_path, monkeypatch)
    assert [r for r in ship_check.find_runs(HAND, rig.home, [copy.parent])[0] if r.name == P8C] == [rig.runs / P8C]
    report = rig.report(runs=[copy.parent])
    assert item(report, "Set aside").state == HOLD and not report.ready
    assert not any(i.title == "Run copies" for i in report.items)


def test_ended_copies_of_a_run_that_differ_hold_the_hand(tmp_path, monkeypatch):
    """Two ended copies that differ: either may hold a failed check the other does not, so the hand is held,
    whichever copy is read first. Equal copies say nothing."""
    rig, copy = _stale_copy(tmp_path, monkeypatch)
    shutil.rmtree(copy / P8C)
    shutil.copytree(rig.runs / P8C, copy / P8C)
    assert not any(i.title == "Run copies" for i in rig.report(runs=[copy.parent]).items)
    rig.write_json(copy / P8C / "proposed" / "check.json", {**check(), "differs": [], "of": str(rig.runs / P8), "ok": True})
    report = rig.report(runs=[copy.parent])                  # the copy says P8 passed; the rig's says it failed
    c = item(report, "Run copies")
    assert c.state == HOLD and not report.ready
    assert c.says == f"1 run(s) differ between the places they were found in: {P8C} ({copy} and {rig.runs})"
    assert c.todo.startswith("Run this check where the rig's runs are (on the Pi, without --runs)")


def _measured_from(rig, run, parent):
    """`run`'s calibration archive holds `parent`'s ranges as in force (start_from.parent_info: "archive")."""
    rig.write_yaml(rig.runs / run / f"calib_q{run}" / "joint_ranges.yaml", ranges_doc(parent))


def test_a_measurement_from_a_map_whose_check_failed_for_its_map_is_held_for_diego(tmp_path):
    """start_from's rule: a map measured from a failed map, directly or through others, has its
    knots; the shipping check holds it for Diego even when its own check passes."""
    rig = Rig(tmp_path)
    rig.measurement("20261130-100000")
    rig.check("20261130-110000", of="20261130-100000", thumb_dip=4.0)       # failed for its map
    rig.measurement("20261130-150000")
    rig.check("20261130-160000", of="20261130-150000")
    _measured_from(rig, "20261130-150000", "20261130-100000")
    rig.measurement()
    rig.check()
    _measured_from(rig, M1, "20261130-150000")
    report = rig.report(accept_warning=True)
    lin = item(report, "Lineage")
    assert lin.state == HOLD and not report.ready and item(report, "Check").state == OK
    assert lin.says == (f"{M1} was measured from 20261130-100000 (2 maps down), whose check failed for its map: it "
                        "inherited its knots")
    _measured_from(rig, M1, "20261130-100000")
    assert "(directly)" in item(rig.report(), "Lineage").says


def test_a_parent_that_cannot_be_told_is_stood_in_for_as_start_from_does(tmp_path):
    rig = Rig(tmp_path)
    rig.measurement("20261130-100000")
    rig.check("20261130-110000", of="20261130-100000", thumb_dip=4.0)
    rig.measurement()                                    # no archive of its ranges: its parent cannot be told
    rig.check()
    lin = item(rig.report(), "Lineage")
    assert lin.state == HOLD and lin.says.startswith(f"{M1} was measured from 20261130-100000 (directly)")
    assert f"the parent of {M1} cannot be told" in lin.says
    rig.write_yaml(rig.runs / M1 / f"calib_q{M1}" / "hand_map.yaml", {"joint_ranges": "model"})   # from the model's ranges
    report = rig.report()
    assert report.ready and not any(i.title == "Lineage" for i in report.items)


def test_a_map_failed_only_on_its_errors_is_no_failed_lineage(tmp_path):
    """A check that set the hand aside (commanded or motor error) is no map failure: no lineage hold, though
    the set-aside holds the hand under the same motor calibration."""
    rig = Rig(tmp_path)
    rig.measurement("20261130-100000")
    rig.check("20261130-110000", of="20261130-100000", steer=5.0)
    rig.measurement()
    rig.check()
    _measured_from(rig, M1, "20261130-100000")
    report = rig.report()
    assert not any(i.title == "Lineage" for i in report.items) and item(report, "Check").state == HOLD


def test_a_check_without_a_verdict_is_not_ready(rig):
    rig.check("20261201-110000", ended=False)
    assert "has no verdict" in item(rig.report(), "Check").says


def test_a_check_that_passed_with_a_warning_holds_the_hand_for_diego(rig):
    rig.check("20261201-110000", steer=4.5)
    report = rig.report()
    assert item(report, "Check").state == HOLD and "commanded error 4.50° is over 4.2°" in item(report, "Check").says
    assert rig.report(accept_warning=True).ready


def test_the_newest_check_decides_not_an_older_passing_one(rig):
    rig.check("20261201-110000", n=8)                  # too few poses solved: check again
    c = item(rig.report(), "Check")
    assert c.state == FAIL and "only 8 of the check's 12 poses" in c.says and "sits firmly" in c.todo


# ---- the report and the command line ------------------------------------------------------------------


def test_not_ready_lists_what_is_missing_and_what_to_do(rig):
    rig.check("20261201-110000", short=3.6)
    text = rig.report(rig.board(calibrated=False)).text()
    lines = text.splitlines()
    assert lines[lines.index("NOT READY") + 1] == "What is missing, and what to do:"
    assert "  1. Store:" in text and "  2. Motor calibration:" in text and "  3. Check:" in text
    assert text.count("     To do: ") == 3 and "differ in calibrated flag" in text


def test_the_command_line_exits_0_when_ready_and_1_when_not(rig, capsys):
    args = ["--dump", str(rig.dump(rig.board())), "--orca-home", str(rig.home)]
    assert ship_check.main(args) == 0 and capsys.readouterr().out.rstrip().endswith("SHIPPING READY")
    assert ship_check.main(args + ["--json"]) == 0 and json.loads(capsys.readouterr().out)["ready"] is True
    rig.check("20261201-110000", short=3.6)
    assert ship_check.main(args) == 1


def test_the_command_lines_paths_may_start_with_the_home_and_an_option_is_never_taken_as_a_value(rig, monkeypatch):
    monkeypatch.setenv("HOME", str(rig.root))
    dump = rig.dump(rig.board())
    assert ship_check.main(["--dump", f"~/dumps/{dump.name}", "--orca-home", "~/orca", "--hand-dir",
                            f"~/orca/hands/{HAND}", "--runs", f"~/orca/rigs/{RIG}/runs"]) == 0
    with pytest.raises(SystemExit) as exc:
        ship_check.main(["--dump", "--json"])
    assert exc.value.code == 2


def test_a_hand_folders_board_copy_is_that_hands(rig):
    (rig.hand / "board.bin").write_bytes(rig.board())
    reading = ship_check.read_dump(str(rig.hand / "board.bin"))
    assert (reading.hand_id, reading.board_id, reading.hand_dir) == (HAND, BID, str(rig.hand))


# ---- reading a board over its port (a fake link: only reads may reach it) ---------------------------


class FakeBoard:
    """A board on a serial link: answers ORCA_INFO? and ORCA_CAL? (chunks of 64 bytes)."""

    def __init__(self, blob, fw=4, bid=BID, store=True):
        self.blob, self.fw, self.bid, self.store = blob, fw, bid, store
        self.sent, self.out = [], bytearray()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def reset_input_buffer(self):
        self.out.clear()

    def flush(self):
        pass

    def read(self, n):
        chunk = bytes(self.out[:n])
        del self.out[:n]
        return chunk

    def write(self, data):
        data = bytes(data)
        self.sent.append(data)
        if data == b"ORCA_INFO?\n":
            self.out += f"ORCA:MOTOR;SIDE=L;HW=211;FW={self.fw};SN={HAND};BID={self.bid}\n".encode()
        elif data == b"ORCA_CAL?\n" and self.fw >= 4:
            crc = board_store.crc16(self.blob)
            self.out += (f"ORCA:CAL;SLOT=0;SEQ=5;LEN={len(self.blob)};CRC={crc:04X};CHUNK=64\n".encode()
                         if self.store else b"ORCA:CAL;NONE\n")
        elif data.startswith(b"ORCA_CAL?") and self.fw >= 4:
            i = int(data[9:-1])
            part = self.blob[i * 64:(i + 1) * 64]
            self.out += f"ORCA:CALD;{i};{board_store.crc16(part):04X};{part.hex().upper()}\n".encode()
        return len(data)


@pytest.fixture
def quick(monkeypatch):
    monkeypatch.setattr(board_store_link, "METADATA_TIMEOUT_S", 0.05)
    monkeypatch.setattr(ship_check, "INFO_ATTEMPTS", 1)


def only_reads(board):
    return all(s == b"ORCA_INFO?\n" or s.startswith(b"ORCA_CAL?") for s in board.sent)


def test_a_board_on_its_port_is_read_without_a_write_and_is_ready(rig, quick):
    board = FakeBoard(rig.board())
    reading = ship_check.read_port("/dev/cu.usbmodemXXXX", BID, open_link=lambda: board)
    assert reading.blob == rig.board() and reading.firmware == 4 and only_reads(board)
    report = ship_check.evaluate(reading, rig.home)
    assert report.ready, report.text()
    assert "firmware 4" in item(report, "Identity").says


def test_firmware_3_keeps_no_store_and_is_not_ready(rig, quick):
    board = FakeBoard(rig.board(), fw=3)
    report = ship_check.evaluate(ship_check.read_port("/dev/cu.usbmodemXXXX", open_link=lambda: board), rig.home)
    assert item(report, "Identity").state == FAIL and "firmware 3 keeps no calibration" in item(report, "Identity").says
    assert item(report, "Store").says.startswith("the board did not answer ORCA_CAL?")
    assert "Diego flashes firmware 4" in item(report, "Identity").todo and only_reads(board)


def test_another_board_on_the_port_is_refused_before_its_store_is_asked_for(rig, quick):
    board = FakeBoard(rig.board(), bid="FEDCBA9876543210")
    with pytest.raises(Refused, match="is board FEDCBA9876543210, not 0123456789ABCDEF"):
        ship_check.read_port("/dev/cu.usbmodemXXXX", BID, open_link=lambda: board)
    assert board.sent == [b"ORCA_INFO?\n"]


def test_a_board_holding_no_store_is_not_ready(rig, quick):
    board = FakeBoard(rig.board(), store=False)
    report = ship_check.evaluate(ship_check.read_port("/dev/cu.usbmodemXXXX", open_link=lambda: board), rig.home)
    assert item(report, "Store").says == "the board says it holds no calibration store" and only_reads(board)


def test_a_port_another_program_holds_is_refused(quick):
    def busy():
        raise OSError("Could not exclusively lock port")
    with pytest.raises(Refused, match="use --console"):
        ship_check.read_port("/dev/cu.usbmodemXXXX", open_link=busy)


def test_a_board_whose_store_and_answer_disagree_is_not_ready(rig, quick):
    board = FakeBoard(rig.board(identity=BoardIdentity(side="right", hw_version=211, serial=HAND)))
    report = ship_check.evaluate(ship_check.read_port("/dev/cu.usbmodemXXXX", open_link=lambda: board), rig.home)
    assert "the board says side left, its store right" in item(report, "Identity").says


# ---- asking the console (a fake GET) ------------------------------------------------------------------


def console(rig, **over):
    (rig.hand / "board.bin").write_bytes(rig.board())
    units = {"motor": {"in_force": "computer", "board_source": "connect",
                       "board": {"measured_at": CAL["calibrated_at"]}},
             "ranges": {"in_force": "computer", "board_source": "connect",
                        "board": {"measured_at": ranges_doc(M1)["measured_at"]}}}
    answers = {"/api/status": {"state": "connected", "board_side": "left", "board_hardware_version": 211},
               "/api/operation": {"operation": {"kind": "board_write", "state": "done"}},
               "/api/visual-calibration/hand-chain": {"state": "done"},
               "/api/visual-calibration/hand-run": {"state": "done"},
               "/api/hand/info": {"hand": {"id": HAND, "folder": str(rig.hand), "units": units}},
               "/api/visual-calibration/board-write": {"board": {
                   "known": True, "source": "connect", "ranges": ["index_abd", "wrist"],
                   "map": {"kind": "coupled-hinge", "shape": "shape-0", "joints": ["index_abd", "wrist"]}}}}
    answers.update(over)
    asked = []

    def get(path):
        asked.append(path)
        value = answers[path]
        if isinstance(value, Exception):
            raise value
        return value
    return get, asked


def test_the_console_is_asked_by_get_only_and_its_hand_is_ready(rig):
    get, asked = console(rig)
    reading = ship_check.read_console("http://console", BID, get=get)
    report = ship_check.evaluate(reading, rig.home)
    assert report.ready, report.text()
    assert "not reported by the console" in item(report, "Identity").says
    assert set(asked) <= {"/api/status", "/api/operation", "/api/visual-calibration/hand-chain", "/api/hand/info",
                          "/api/visual-calibration/board-write", "/api/visual-calibration/hand-run"}


def test_the_console_is_refused_while_it_runs_something_or_holds_another_board(rig):
    get, _ = console(rig, **{"/api/operation": {"operation": {"kind": "board_write", "state": "running"}}})
    with pytest.raises(Refused, match="running board_write"):
        ship_check.read_console("http://console", get=get)
    get, _ = console(rig, **{"/api/visual-calibration/hand-chain": {"state": "running"}})
    with pytest.raises(Refused, match="chain is still running"):
        ship_check.read_console("http://console", get=get)
    get, _ = console(rig)
    with pytest.raises(Refused, match="not FEDCBA9876543210"):
        ship_check.read_console("http://console", "FEDCBA9876543210", get=get)
    get, _ = console(rig, **{"/api/status": {"state": "disconnected"}})
    with pytest.raises(Refused, match="no hand is connected"):
        ship_check.read_console("http://console", get=get)


def test_a_store_copy_the_console_did_not_read_this_session_is_not_ready(rig):
    get, _ = console(rig)
    info = get("/api/hand/info")
    for u in info["hand"]["units"].values():
        u["board_source"] = "copy"
    report = ship_check.evaluate(ship_check.read_console("http://console", get=get), rig.home)
    store = item(report, "Store")
    assert store.state == FAIL and "did not read this hand's board this session" in store.says
    assert "Reconnect" in store.todo


def test_a_store_copy_other_than_the_board_the_console_read_is_not_ready(rig):
    get, _ = console(rig, **{"/api/visual-calibration/board-write": {"board": {
        "known": True, "source": "connect", "ranges": ["index_abd", "wrist"], "map": None}}})
    report = ship_check.evaluate(ship_check.read_console("http://console", get=get), rig.home)
    assert "another joint map than the copy's" in item(report, "Store").says


def test_the_console_is_refused_while_a_hand_run_runs_or_its_folder_is_elsewhere(rig):
    get, _ = console(rig, **{"/api/visual-calibration/hand-run": {"state": "running"}})
    with pytest.raises(Refused, match="hand run .* is still running"):
        ship_check.read_console("http://console", get=get)
    get, _ = console(rig, **{"/api/hand/info": {"hand": {"id": HAND, "folder": "/home/orca/orca_rig/hands/x"}}})
    with pytest.raises(Refused, match="is not on this computer"):
        ship_check.read_console("http://console", get=get)


def test_a_console_that_saw_several_boards_for_the_hand_is_refused_with_an_expected_board(rig):
    rig.write_yaml(rig.hand / "hand.yaml", {"schema": 1, "id": HAND, "aliases": {"board_id": [BID, "FEDCBA9876543210"]}})
    get, _ = console(rig)
    with pytest.raises(Refused, match="was seen with boards"):
        ship_check.read_console("http://console", BID, get=get)


def test_console_dates_or_identity_other_than_the_store_copys_are_not_ready(rig):
    get, _ = console(rig, **{"/api/status": {"state": "connected", "board_side": "right", "board_hardware_version": 210}})
    says = item(ship_check.evaluate(ship_check.read_console("http://console", get=get), rig.home), "Store").says
    assert "the console's board is a right hand, the copy's a left hand" in says and "hardware 210, the copy's 211" in says
    get, _ = console(rig)
    get("/api/hand/info")["hand"]["units"]["motor"]["board"]["measured_at"] = "2026-11-30T00:00:00Z"
    says = item(ship_check.evaluate(ship_check.read_console("http://console", get=get), rig.home), "Store").says
    assert "the console's board motor calibration was measured 2026-11-30T00:00:00Z" in says


def test_the_console_itself_reads_its_hand_as_its_get_endpoints_say_and_the_same_rules_decide(rig):
    """The console's end of the chain (read_connected, in its own process) sees what read_console sees."""
    get, _ = console(rig)
    hand = get("/api/hand/info")["hand"]
    reading = ship_check.read_connected(HAND, rig.hand, side="left", hw=211, firmware=4, units=hand["units"],
                                        write_state=get("/api/visual-calibration/board-write"), where="the console")
    report = ship_check.evaluate(reading, rig.home)
    assert report.ready and report.verdict == "ready", report.text()
    assert report.as_dict()["verdict"] == "ready" and "firmware 4" in item(report, "Identity").says
    over = ship_check.evaluate(ship_check.read_connected(HAND, rig.hand, firmware=3, units=hand["units"]), rig.home)
    assert over.verdict == "not_ready" and "firmware 3 keeps no calibration" in item(over, "Identity").says
    for u in hand["units"].values():
        u["board_source"] = "copy"
    stale = ship_check.evaluate(ship_check.read_connected(HAND, rig.hand, units=hand["units"]), rig.home)
    assert item(stale, "Store").state == FAIL and "did not read this hand's board this session" in item(stale, "Store").says
    with pytest.raises(Refused, match="which hand is connected"):
        ship_check.read_connected(None, rig.hand)
    with pytest.raises(Refused, match="is not on this computer"):
        ship_check.read_connected(HAND, rig.root / "elsewhere")


def test_a_hand_held_only_for_diego_is_a_hold_not_a_missing_piece(tmp_path):
    r = Rig(tmp_path)
    r.measurement(accuracy="warn")
    r.check()
    report = r.report()
    assert not report.ready and report.verdict == "hold", report.text()


def test_the_console_get_sends_no_body_and_no_proxy_is_used(monkeypatch):
    import urllib.request
    sent = []

    class Reply:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

        def read(self):
            return b'{"state": "connected"}'

    class Opener:
        def __init__(self, *handlers):
            sent.append(("proxies", [getattr(h, "proxies", None) for h in handlers]))

        def open(self, url, data=None, timeout=None):
            sent.append((url, data))
            return Reply()
    monkeypatch.setattr(urllib.request, "build_opener", Opener)
    assert ship_check.http_get("http://console/")("/api/status") == {"state": "connected"}
    assert sent == [("proxies", [{}]), ("http://console/api/status", None)]


# ---- real boards and runs, read only (paths from the environment; skipped without them) -------------


def _data(name):
    value = os.environ.get(name)
    return Path(value) if value and Path(value).is_dir() else None


RIG_HOME = _data("SHIP_CHECK_RIG_HOME")        # a rig computer's ORCA_HOME: hands/ and rigs/
MIRROR = _data("SHIP_CHECK_MIRROR")            # a worker's mirror of the Pi: rigs/ only
DUMPS = [Path(p) for p in os.environ.get("SHIP_CHECK_DUMPS", "").split(os.pathsep) if p and Path(p).is_dir()]


def _snapshot(roots):
    """Every file the check may read, with its size and time: the hands' folders and the runs' small files."""
    out = {}
    for root in roots:
        for p in list(root.glob("hands/**/*")) + list(root.glob("rigs/*/runs/*/*/*.yaml")) + \
                list(root.glob("rigs/*/runs/*/*/proposed/*")) + list(root.glob("rigs/*/runs/*/*/calib_*/*")):
            if p.is_file():
                st = p.stat()
                out[str(p)] = (st.st_size, st.st_mtime_ns)
    return out


@pytest.mark.skipif(RIG_HOME is None, reason="SHIP_CHECK_RIG_HOME is not set")
def test_real_boards_and_runs_give_a_verdict_and_nothing_is_written():
    before = _snapshot([RIG_HOME])
    verdicts = {}
    for copy in sorted(RIG_HOME.glob("hands/*/board.bin")):
        report = ship_check.evaluate(ship_check.read_dump(str(copy)), RIG_HOME)
        text = report.text()
        assert report.ready == text.rstrip().endswith("SHIPPING READY") and (report.ready or "\nNOT READY\n" in text)
        verdicts[copy.parent.name] = report.ready
        if report.ready:
            assert set(states(report).values()) == {OK}
    assert True in verdicts.values() and False in verdicts.values(), verdicts
    assert _snapshot([RIG_HOME]) == before


@pytest.mark.skipif(not DUMPS or RIG_HOME is None, reason="SHIP_CHECK_DUMPS or SHIP_CHECK_RIG_HOME is not set")
def test_real_dumps_read_and_another_board_id_is_refused():
    dumps = sorted(p for d in DUMPS for p in d.rglob("*.bin"))
    assert dumps
    for dump in dumps:
        reading = ship_check.read_dump(str(dump))
        report = ship_check.evaluate(reading, RIG_HOME)
        assert item(report, "Store").state in (OK, FAIL) and item(report, "Identity").says
        if reading.board_id:
            with pytest.raises(Refused):
                ship_check.read_dump(str(dump), expect_bid="0" * 16)


@pytest.mark.skipif(MIRROR is None or not DUMPS, reason="SHIP_CHECK_MIRROR or SHIP_CHECK_DUMPS is not set")
def test_a_real_board_holding_an_older_map_than_the_mirrors_newest_measurement_is_not_ready():
    before = _snapshot([MIRROR])
    hands = {p.name for p in MIRROR.glob("rigs/*/runs/*") if p.is_dir()}
    seen = 0
    for dump in sorted(p for d in DUMPS for p in d.rglob("*.bin")):
        try:
            store = board_store.unpack(dump.read_bytes())
        except board_store.BoardStoreError:
            continue
        if store.identity.serial not in hands or not store.joint_ranges:
            continue
        report = ship_check.evaluate(ship_check.read_dump(str(dump)), MIRROR)
        newest, _ = ship_check.find_runs(store.identity.serial, MIRROR)
        board_run = ship_check._board_run(store)[0]
        measured = [r for r in newest if r.name == board_run]
        if not measured:
            m = item(report, "Measurement")
            assert m.state == FAIL and f"the board holds the ranges of run {board_run}" in m.says
            assert not report.ready
            seen += 1
    assert seen, "no dump of a mirrored hand holds a map from before the mirror"
    assert _snapshot([MIRROR]) == before
