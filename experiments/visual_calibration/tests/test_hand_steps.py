"""The hand steps after a measurement, each on its own: whether a run succeeded, which ranges may go
onto the board."""
import json

import pytest
from orca_core import hand_store
from orca_core.utils.utils import read_yaml

from hand_study import paths, run_hand
from visual_calibration.rig_config import RigConfig

HAND = "ser-0001"
FIT = {"n": 70, "rms": 1.0, "t_span": [0.0, 1.0]}
STOPS = {"index_mcp": {**FIT, "old": [-20.0, 100.0], "new": [-15.0, 95.0], "identifiable": True},
         "wrist": {**FIT, "old": [-30.0, 30.0], "new": [-30.0, 30.0], "identifiable": False},
         "thumb_dip": {**FIT, "old": [0.0, 90.0], "new": [0.0, 90.0], "identifiable": False, "uncalibrated": True}}


def measured(state: dict | None = None, recorded=("index_mcp",), protocol="night_quick") -> "paths.Path":
    """A measurement run of HAND on the rig, its night ended as `state`, its fit recording `recorded`."""
    run = paths.new_run(RigConfig.load(), HAND, protocol=protocol, tag="t")
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": []}))
    (run / "night" / "workers.json").write_text("[]")
    (run / "night" / "t.state.json").write_text(json.dumps(state or {"state": "done", "done": {}}))
    (run / "proposed").mkdir()
    rec = {"path": "/h/joint_ranges.yaml" if recorded else None, "recorded": list(recorded), "rejected": {}, "gone": []}
    (run / "proposed" / "hardstops.json").write_text(json.dumps({"n": 70, "stops": STOPS, "joint_ranges": rec}))
    return run


def test_a_run_succeeds_only_when_it_finished_and_recorded_a_joint():
    ok = run_hand.outcome(measured())
    assert ok == {"successful": True, "why": None, "recorded": ["index_mcp"], "missing": ["thumb_dip", "wrist"]}
    cases = {"the run failed: Abort('no hand')": {"state": "aborted", "error": "Abort('no hand')", "done": {}},
             "the run did not finish: it was stopped, or is still running": {"state": "running", "done": {}},
             "the run reached its deadline before accuracy": {"state": "done", "cut_short": "accuracy", "done": {}}}
    for why, state in cases.items():
        o = run_hand.outcome(measured(state))
        assert (o["successful"], o["why"]) == (False, why)
    o = run_hand.outcome(measured(recorded=()))
    assert not o["successful"] and "no joint passed" in o["why"] and len(o["missing"]) == 3


def test_the_newest_successful_measurement():
    first = measured()
    measured({"state": "aborted", "error": "x", "done": {}})
    assert run_hand.latest_successful(HAND) == first, "the newer measurement failed"
    assert run_hand.results(first)["outcome"]["successful"]


def ranges_file(run, roms=None, source=None):
    folder = hand_store.hand_dir(HAND)
    folder.mkdir(parents=True, exist_ok=True)
    hand_store.write_joint_ranges(folder, roms or {"index_mcp": [-15.0, 95.0]},
                                  source=source or f"camera rig {paths.run_info(run)['rig']}, run {run.name}, "
                                                   f"sessions t-N07-short, calibration q{run.name}")
    return read_yaml(folder / hand_store.JOINT_RANGES_FILE)


def test_only_a_successful_run_s_ranges_may_go_onto_the_board():
    run = measured()
    assert run_hand.ranges_run(HAND, ranges_file(run)) == (run, None)
    assert "no measured joint ranges" in run_hand.ranges_run(HAND, {})[1]
    assert "not measured by a run on a camera rig" in run_hand.ranges_run(HAND, ranges_file(run, source="by hand"))[1]
    edited = ranges_file(run, roms={"index_mcp": [-15.0, 96.0]})
    assert "no longer holds what run" in run_hand.ranges_run(HAND, edited)[1]
    more = ranges_file(run, roms={"index_mcp": [-15.0, 95.0], "wrist": [-30.0, 30.0]})
    assert "no longer holds what run" in run_hand.ranges_run(HAND, more)[1]
    failed = measured({"state": "aborted", "error": "Abort('a solve worker died')", "done": {}})
    why = run_hand.ranges_run(HAND, ranges_file(failed))[1]
    assert f"{failed.name}, did not succeed: the run failed: Abort('a solve worker died')" in why
    gone = ranges_file(run, source=f"camera rig {paths.run_info(run)['rig']}, run 20200101-000000, sessions x")
    assert "is not on this computer" in run_hand.ranges_run(HAND, gone)[1]
    assert "is not on this computer" in run_hand.ranges_run("ser-0002", ranges_file(run))[1], "another hand's run"
