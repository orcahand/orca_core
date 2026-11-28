"""The hand steps after a measurement, each on its own: whether a run succeeded, which ranges may go
onto the board, the camera check after the write, and the board write from the command line."""
import json

import pytest
from orca_core import hand_store
from orca_core.utils.utils import read_yaml

from hand_study import night, night_check, paths, quick, run_hand, write_board
from visual_calibration.rig_config import RigConfig

HAND = "ser-0001"
FIT = {"n": 70, "rms": 1.0, "t_span": [0.0, 1.0]}
STOPS = {"index_mcp": {**FIT, "old": [-20.0, 100.0], "new": [-15.0, 95.0], "identifiable": True},
         "wrist": {**FIT, "old": [-30.0, 30.0], "new": [-30.0, 30.0], "identifiable": False},
         "thumb_dip": {**FIT, "old": [0.0, 90.0], "new": [0.0, 90.0], "identifiable": False, "uncalibrated": True}}


def measured(state: dict | None = None, recorded=("index_mcp",), protocol=run_hand.MEASURE,
             returncode: int | None = 0) -> "paths.Path":
    """A measurement run of HAND on the rig, its night ended as `state` with exit code `returncode`
    (None: the run has not ended), its fit recording `recorded`."""
    run = paths.new_run(RigConfig.load(), HAND, protocol=protocol, tag="t")
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": []}))
    (run / "night" / "workers.json").write_text("[]")
    (run / "night" / "t.state.json").write_text(json.dumps(state or {"state": "done", "done": {}}))
    (run / "proposed").mkdir()
    rec = {"path": "/h/joint_ranges.yaml" if recorded else None, "recorded": list(recorded), "rejected": {}, "gone": []}
    (run / "proposed" / "hardstops.json").write_text(json.dumps({"n": 70, "stops": STOPS, "joint_ranges": rec}))
    if returncode is not None:
        run_hand.finish(run, returncode)
    return run


def test_a_run_succeeds_only_when_it_finished_and_recorded_a_joint():
    ok = run_hand.outcome(measured())
    assert ok == {"successful": True, "why": None, "recorded": ["index_mcp"], "missing": ["thumb_dip", "wrist"],
                  "in_force": "/h/joint_ranges.yaml"}
    cases = {"the run failed: Abort('no hand')": {"state": "aborted", "error": "Abort('no hand')", "done": {}},
             "the run did not finish: it was stopped, or is still running": {"state": "running", "done": {}},
             "the run reached its deadline before accuracy": {"state": "done", "cut_short": "accuracy", "done": {}}}
    for why, state in cases.items():
        o = run_hand.outcome(measured(state))
        assert (o["successful"], o["why"]) == (False, why)
    o = run_hand.outcome(measured(recorded=()))
    assert not o["successful"] and "no joint passed" in o["why"] and len(o["missing"]) == 3
    o = run_hand.outcome(measured(returncode=None))
    assert (o["successful"], o["why"]) == (False, "measured before verdicts were recorded: measure again")


def test_a_run_without_a_verdict_is_running_killed_or_from_before_verdicts_and_never_successful(monkeypatch):
    """No verdict in run.yaml: still running while its run_hand process lives, killed before its verdict
    once that is gone, and a run from before verdicts (no process named) is never taken for successful."""
    import os
    import subprocess
    import sys
    old = measured(returncode=None)
    why = "measured before verdicts were recorded: measure again"
    assert run_hand.outcome(old)["why"] == why and run_hand.results(old)["outcome"]["why"] == why
    assert run_hand.results(old)["joint_ranges"] is None and run_hand.latest_successful(HAND) is None
    assert run_hand.ranges_run(HAND, ranges_file(old))[1].endswith(f"{old.name}, did not succeed: {why}")
    info = paths.run_info(old)
    paths.write_yaml_atomic(old / paths.RUN_FILE, {**info, run_hand.RUNNER_KEY: os.getpid()})
    assert run_hand.outcome(old)["why"] == "the run has not ended: it is still running"
    gone = subprocess.Popen([sys.executable, "-c", "pass"])
    gone.wait()
    paths.write_yaml_atomic(old / paths.RUN_FILE, {**info, run_hand.RUNNER_KEY: gone.pid})
    assert run_hand.outcome(old)["why"] == "the run was stopped or killed before it recorded its verdict: measure again"
    assert run_hand.latest_successful(HAND) is None


def test_a_night_that_says_done_but_exits_non_zero_is_not_successful_anywhere():
    """One verdict, recorded at the run's end (run_hand.finish, run.yaml): every reader requires it."""
    good = measured()
    bad = measured(returncode=1)
    assert paths.run_info(bad)["successful"] is False and paths.run_info(bad)["why"] == "the night exited with 1"
    assert paths.run_info(good)["successful"] is True and paths.run_info(good)["why"] is None
    o = run_hand.outcome(bad)
    assert (o["successful"], o["why"], o["in_force"]) == (False, "the night exited with 1", None)
    assert run_hand.results(bad)["outcome"]["successful"] is False and run_hand.results(bad)["joint_ranges"] is None
    assert run_hand.latest_successful(HAND) == good, "the newer one exited non-zero"
    why = run_hand.ranges_run(HAND, ranges_file(bad))[1]
    assert f"{bad.name}, did not succeed: the night exited with 1" in why, "Write to board refuses it"
    check = paths.new_run(RigConfig.load(), HAND, protocol=run_hand.CHECK, tag="c", check_of=str(good))
    (check / "night").mkdir()
    (check / "night" / "c.json").write_text(json.dumps({"tag": "c", "steps": []}))
    (check / "night" / "c.state.json").write_text(json.dumps({"state": "done", "done": {}}))
    (check / "proposed").mkdir()
    (check / "proposed" / "check.json").write_text(json.dumps({"n": 6, "poses": 6, "min_solved": 6, "ok": True}))
    assert run_hand.check_outcome(check)["why"] == "checked before verdicts were recorded: check again"
    assert run_hand.finish(check, 2) == {"successful": False, "why": "the night exited with 2"}


def test_a_failed_run_leaves_the_hand_s_ranges_and_a_successful_one_makes_its_own_the_hand_s():
    from hand_study import hardstops
    folder = hand_store.hand_dir(HAND)
    folder.mkdir(parents=True, exist_ok=True)
    hand_store.write_joint_ranges(folder, {"ring_mcp": [-20.0, 100.0]}, source="an earlier run")
    before = (folder / hand_store.JOINT_RANGES_FILE).read_bytes()

    def staged(state, returncode):
        run = measured(state, returncode=None)
        hardstops.record_ranges(HAND, {"index_mcp": STOPS["index_mcp"]}, f"camera rig "
                                f"{paths.run_info(run)['rig']}, run {run.name}, sessions t-N07-short",
                                stage=run / "proposed")
        rec = {**json.loads((run / "proposed" / "hardstops.json").read_text())}
        rec["joint_ranges"]["staged"] = str(run / "proposed" / hand_store.JOINT_RANGES_FILE)
        (run / "proposed" / "hardstops.json").write_text(json.dumps(rec))
        return run, run_hand.finish(run, returncode)

    for state, rc in (({"state": "aborted", "error": "Abort('a solve worker died')", "done": {}}, 1),
                      ({"state": "done", "done": {}}, 1)):
        run, o = staged(state, rc)
        assert not o["successful"] and (folder / hand_store.JOINT_RANGES_FILE).read_bytes() == before
    run, o = staged({"state": "done", "done": {}}, 0)
    assert o["successful"] and o["in_force"] == "/h/joint_ranges.yaml"
    now = folder / hand_store.JOINT_RANGES_FILE
    assert now.read_bytes() == (run / "proposed" / hand_store.JOINT_RANGES_FILE).read_bytes()
    assert run_hand.ranges_run(HAND, read_yaml(now)) == (run, None), "the source names the run: writable"


def test_a_run_s_verdict_is_recorded_before_its_ranges_are_the_hand_s_and_undone_when_they_cannot_be(monkeypatch):
    from hand_study import hardstops
    seen = []

    def promote(run, hand_id):
        seen.append(paths.run_info(run).get("successful"))
        raise OSError("disk full")
    monkeypatch.setattr(hardstops, "promote_ranges", promote)
    run = measured()
    assert seen == [True], "the verdict was in run.yaml before the hand's file was touched"
    o = run_hand.outcome(run)
    assert not o["successful"] and o["why"] == "its ranges could not be made the hand's (OSError: disk full)"
    assert paths.run_info(run)["successful"] is False and run_hand.latest_successful(HAND) is None


def test_checks_are_not_measurements():
    first = measured()
    measured({"state": "aborted", "error": "x", "done": {}})
    check = measured(protocol=run_hand.CHECK)
    assert run_hand.is_check(check) and not run_hand.is_check(first)
    assert run_hand.latest_run(HAND) != check and run_hand.latest_run(HAND, check=True) == check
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


def test_ranges_measured_before_the_rig_took_its_rig_id_may_still_go_onto_the_board():
    """The hand's joint_ranges.yaml (and its board's copy) name the rig by its folder, which stays."""
    from visual_calibration import rig_home
    run = measured()
    doc, folder = ranges_file(run), paths.run_info(run)["rig"]
    rig_home.adopt_id(folder, "rig-1")
    assert run_hand.ranges_run(HAND, doc) == (run, None) and run_hand.latest_successful(HAND) == run
    assert run_hand.latest_successful(HAND, rig_id="rig-1") == run == run_hand.latest_run(HAND, rig_id=folder)


def test_the_check_is_12_of_the_fixed_held_out_poses_with_every_joint_exercised():
    from hand_study import protocols
    from hand_study.configs import JOINTS
    doc = protocols.heldout_doc()
    ids = protocols.check_ids()
    assert len(ids) == night_check.CHECK_POSES == 12 and set(ids) <= {c["id"] for c in doc["configs"]}
    assert night_check.CHECK_MIN_SOLVED == 10 and night_check.CHECK_RETAKES == 1 and night_check.RECHECKS == 1
    share = {c["id"]: protocols.convert(c["q"], doc["rom"], {j: [0.0, 1.0] for j in JOINTS}) for c in doc["configs"]}
    for j in JOINTS:                        # every joint moves over most of its range across the check poses
        u = [share[i][j] for i in ids]
        assert max(u) - min(u) >= 0.6, j


def test_a_check_with_too_many_poses_colliding_is_not_planned(monkeypatch):
    from hand_study import protocols
    from hand_study.configs import JOINTS, ROM
    rom = {j: list(map(float, ROM[j])) for j in JOINTS}
    poses, skipped = night_check.check_block(rom)
    assert len(poses) + len(skipped) == 12 and len(poses) >= night_check.CHECK_MIN_SOLVED
    real = protocols.collision_free

    def touching(b, configs):
        kept, skip = real(b, configs)
        return kept[:9], skip + kept[9:]
    monkeypatch.setattr(protocols, "collision_free", touching)
    with pytest.raises(SystemExit, match="3 of its 12 poses collide .* 9 left \\(needs 10\\)"):
        night_check.check_block(rom)


def rows(n_good: int, n_bad: int = 0) -> list[dict]:
    good = [{"id": f"p{k}", "rms_px": 3.0, "motor": {"index_mcp": 0.5}, "measured": {"index_mcp": 41.0}, "split": {}}
            for k in range(n_good)]
    return good + [{"id": f"b{k}", "rms_px": 50.0, "motor": {"index_mcp": 0.5}, "measured": {"index_mcp": 0.0},
                    "split": {}} for k in range(n_bad)]


class InForce:
    """hardstops.Linear of the archived calibration, with the ranges in force."""
    rom = {"index_mcp": (-15.0, 95.0), "wrist": (-30.0, 30.0)}

    def __init__(self, run, rom=None):
        pass

    def joint(self, j, m):
        return 40.0


def test_the_check_accuracy_is_with_the_ranges_in_force(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops
    monkeypatch.setattr(hardstops, "Linear", InForce)
    monkeypatch.setattr(hardstops, "accuracy", lambda R, predict: {"all": {"rms": 1.0, "max": 1.0, "n": len(R)}})
    val = tmp_path / "C01-check"
    for k in range(6):
        (val / "configs" / f"p{k}").mkdir(parents=True)
        (val / "configs" / f"p{k}" / "meta.json").write_text("{}")
    monkeypatch.setattr(analysis, "rows", lambda sessions: rows(6))
    measured_check = {"after": {"all": {"rms": 2.0, "max": 5.0}}, "recorded": ["index_mcp", "wrist"],
                      "stops": {"index_mcp": {"new": [-15.0, 95.0]}, "wrist": {"new": [-28.0, 33.0]}}}
    res = quick.in_force(val, "c1", 6, measured_check)
    assert (res["n"], res["n_all"], res["poses"], res["ok"], res["unsolved"]) == (6, 6, 6, True, [])
    assert res["accuracy"]["all"]["n"] == 6 and res["measured_after"] == measured_check["after"]
    assert res["differs"] == ["wrist"], "in force otherwise than measured: not reconnected"
    monkeypatch.setattr(analysis, "rows", lambda sessions: rows(5, 1)[:5])
    one_off = quick.in_force(val, "c1", 6)
    assert not one_off["ok"] and one_off["unsolved"] == ["p5"], "one pose not solved well fails it, named"


def test_the_check_step_writes_its_numbers_and_fails_with_too_few_solved(tmp_path, monkeypatch):
    from hand_study import collect, hardstops
    of = measured()
    (tmp_path / "C01-check").mkdir()
    monkeypatch.setattr(collect, "run", lambda session, limit=None, log=print: None)
    (of / "proposed" / "accuracy.json").write_text(json.dumps({"after": {"all": {"rms": 2.0}}, "recorded": ["index_mcp"]}))
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    seen = {}

    def in_force(val, run, min_solved, m):
        seen.update(val=val, run=run, min_solved=min_solved, measured=m)
        return {"n": n, "n_all": n, "poses": 12, "min_solved": min_solved, "ok": n >= min_solved,
                "unsolved": [f"p{k}" for k in range(n, 12)], "accuracy": {"all": {"rms": 1.5, "max": 3.0}},
                "measured_after": m["after"], "differs": [], "joints": {}, "failed": [], "not_measured": []}
    monkeypatch.setattr(quick, "in_force", in_force)
    n_ = night.Night.__new__(night.Night)
    n_.log = lambda msg: None
    n_.wait_for_solves = lambda sessions, what: None
    step = {"name": "check", "kind": "check", "run": "c1", "of": str(of), "from": str(tmp_path / "C01-check")}
    n = 12
    n_.check(step)
    res = json.loads((tmp_path / "proposed" / "check.json").read_text())
    assert res["ok"] and res["of"] == str(of) and seen["min_solved"] == night_check.CHECK_MIN_SOLVED
    assert seen["measured"]["stops"] == STOPS, "the measured stops, to tell what is in force"
    n = 9
    for k in range(12):                                     # taken: the retake keeps them in retakes/
        (tmp_path / "C01-check" / "configs" / f"p{k}").mkdir(parents=True, exist_ok=True)
    with pytest.raises(night.Abort, match="solved 9 of its 12 poses well \\(needs 10\\); not solved well: "
                                          "p9 \\(2 attempts\\), p10 \\(2 attempts\\), p11 \\(2 attempts\\)"):
        n_.check(step)
    assert not json.loads((tmp_path / "proposed" / "check.json").read_text())["ok"], "written before it fails"


def check_night(tmp_path, monkeypatch, fails: dict[str, int]):
    """night.check on a 6-pose check block whose stand-in solve fails pose p fails[p] times, then
    solves it; the retakes it asked for, as (pose, retake)."""
    from hand_study import collect, hardstops
    val = tmp_path / "C01-check"
    ids = [f"p{k}" for k in range(6)]
    (val / "configs").mkdir(parents=True)
    (val / "plan.json").write_text(json.dumps({"configs": [{"id": i, "q": {}} for i in ids]}))
    taken = {i: 0 for i in ids}

    def shoot(session, limit=None, log=print):
        for i in ids:
            if not (session / "configs" / i / "meta.json").exists():
                (session / "configs" / i).mkdir(parents=True)
                (session / "configs" / i / "meta.json").write_text("{}")
                taken[i] += 1
    shoot(val)

    def in_force(val_, run, min_solved, m):
        unsolved = [i for i in ids if taken[i] <= fails.get(i, 0)]
        return {"n": 6 - len(unsolved), "n_all": 6, "poses": 6, "min_solved": min_solved,
                "ok": not unsolved, "unsolved": unsolved, "accuracy": {"all": None}, "measured_after": None,
                "differs": []}
    monkeypatch.setattr(quick, "in_force", in_force)
    monkeypatch.setattr(collect, "run", shoot)
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    n_ = night.Night.__new__(night.Night)
    n_.log = lambda msg: None
    n_.wait_for_solves = lambda sessions, what: None
    n_.check({"name": "check", "kind": "check", "run": "c1", "from": str(val)})
    return taken, json.loads((tmp_path / "proposed" / "check.json").read_text())


def test_a_check_pose_not_solved_well_is_taken_again(tmp_path, monkeypatch):
    taken, res = check_night(tmp_path, monkeypatch, {"p3": 1})
    assert res["ok"] and res["attempts"]["p3"] == 2 and taken["p3"] == 2 and taken["p0"] == 1
    assert (tmp_path / "C01-check" / "retakes" / "p3-1" / "meta.json").exists(), "the first photos kept"


def test_a_resumed_check_counts_its_retakes_on_and_keeps_every_look(tmp_path, monkeypatch):
    """The night resumed after a retake: the next retake of that pose is -2 beside -1, never inside it."""
    val = tmp_path / "C01-check"
    (val / "retakes" / "p3-1").mkdir(parents=True)
    (val / "retakes" / "p3-1" / "meta.json").write_text("{}")
    taken, res = check_night(tmp_path, monkeypatch, {"p3": 1})
    assert res["attempts"]["p3"] == 3 and res["attempts"]["p0"] == 1
    assert (val / "retakes" / "p3-2" / "meta.json").exists() and not (val / "retakes" / "p3-1" / "p3").exists()


def test_a_check_pose_still_not_solved_after_its_retake_fails_the_check_loudly(tmp_path, monkeypatch):
    with pytest.raises(night.Abort) as e:
        check_night(tmp_path, monkeypatch, {"p3": 2, "p5": 1})
    assert str(e.value) == ("the check solved 5 of its 6 poses well (needs 10); not solved well: p3 (2 attempts)")
    res = json.loads((tmp_path / "proposed" / "check.json").read_text())
    assert res["attempts"] == {"p0": 1, "p1": 1, "p2": 1, "p3": 2, "p4": 1, "p5": 2} and not res["ok"]


def test_a_check_succeeds_when_it_finished_with_every_pose_solved_and_the_run_s_ranges_in_force():
    of = measured()
    check = paths.new_run(RigConfig.load(), HAND, protocol=run_hand.CHECK, tag="c", check_of=str(of))
    (check / "night").mkdir()
    (check / "night" / "c.json").write_text(json.dumps({"tag": "c", "steps": []}))
    (check / "night" / "c.state.json").write_text(json.dumps({"state": "running", "done": {}}))
    assert run_hand.check_outcome(check)["why"] == "the run did not finish: it was stopped, or is still running"
    (check / "night" / "c.state.json").write_text(json.dumps({"state": "done", "done": {}}))
    assert run_hand.check_outcome(check)["why"] == "the check ended without computing its accuracy"
    assert run_hand.check_results(check) is None
    (check / "proposed").mkdir()
    res = {"n": 6, "n_all": 6, "poses": 6, "min_solved": 6, "ok": True, "unsolved": [], "accuracy": {},
           "measured_after": None, "differs": [], "of": str(of)}
    (check / "proposed" / "check.json").write_text(json.dumps(res))
    assert run_hand.check_outcome(check)["why"] == "checked before verdicts were recorded: check again"
    assert run_hand.finish(check, 0) == {"successful": True, "why": None}
    assert run_hand.check_outcome(check) == {"successful": True, "why": None}
    assert run_hand.check_results(check)["of"] == str(of) and run_hand.check_results(check)["check"] == str(check)
    (check / "proposed" / "check.json").write_text(json.dumps({**res, "differs": ["wrist"]}))
    why = run_hand.check_outcome(check)["why"]
    assert why == (f"the ranges in force are not the ones {of.name} measured for wrist: reconnect the hand (they "
                   "take effect at connect), then check again")
    (check / "proposed" / "check.json").write_text(json.dumps({**res, "n": 5, "ok": False, "unsolved": ["v-random-3"]}))
    (check / "night" / "c.state.json").write_text(json.dumps({"state": "aborted", "error": "Abort(..)", "done": {}}))
    assert run_hand.check_outcome(check)["why"] == ("the check solved 5 of its 6 poses well (needs 6); not "
                                                    "solved well: v-random-3")
    joints = {"ring_pip": {"rms": 5.1, "limit": 4.0, "state": "fail", "first": {"rms": 4.8}}}
    (check / "proposed" / "check.json").write_text(json.dumps({**res, "ok": False, "joints": joints, "failed": ["ring_pip"]}))
    assert run_hand.check_outcome(check)["why"] == ("1 joint over the measurement's RMS on the same poses plus its margin: "
                                                    "ring_pip 5.1° over its limit 4.0° (first 4.8°)")
    assert run_hand.progress(check)["check"] and not run_hand.progress(of)["check"]


def test_a_check_of_anything_but_a_successful_measurement_of_the_hand_is_refused(monkeypatch):
    monkeypatch.setattr(run_hand, "the_hand", lambda hand_id: (HAND, "orcahand-right", {}))
    measured({"state": "aborted", "error": "x", "done": {}})
    with pytest.raises(SystemExit, match="no successful measurement of ser-0001"):
        run_hand.main(HAND, None, 0, "sam", "dynamixel", 1.0, None, True, check=True)
    other = paths.new_run(RigConfig.load(), "ser-0002", protocol=run_hand.MEASURE)
    with pytest.raises(SystemExit, match="is not a measurement of ser-0001"):
        run_hand.main(HAND, None, 0, "sam", "dynamixel", 1.0, None, True, check=other)
    failed = measured({"state": "done", "done": {}}, returncode=1)
    with pytest.raises(SystemExit, match="is not a successful measurement of ser-0001 \\(the night exited with 1\\)"):
        run_hand.main(HAND, None, 0, "sam", "dynamixel", 1.0, None, True, check=failed)
    check = measured(protocol=run_hand.CHECK)
    with pytest.raises(SystemExit, match="is not a measurement of ser-0001"):
        run_hand.main(HAND, None, 0, "sam", "dynamixel", 1.0, None, True, check=check)


def console(ops: list[dict], torque: bool = False, run_id: str = "board_write-1"):
    """A stand-in for orca-ui's API: /status, the start reply (`run_id`), then `ops` as /operation."""
    calls, it = [], iter(ops)

    def call(path, body=None, timeout=120.0):
        calls.append((path, body))
        if path == "/status":
            return {"state": "connected", "torque_enabled": torque}
        if body is not None:
            return {"operation": {"kind": "board_write", "run_id": run_id, "state": "pending"}}
        return {"operation": next(it)}
    return calls, call


def test_the_board_write_runs_on_its_own_through_the_console(monkeypatch):
    op = {"kind": "board_write", "run_id": "board_write-1"}
    calls, call = console([{**op, "state": "running"},
                           {**op, "state": "done", "result": {
                               "written": True, "confirmed": True, "sequence": 5, "newer_on_board": None,
                               "board": {"sequence": 5, "ranges": ["index_mcp", "wrist"]}}}])
    monkeypatch.setattr(write_board, "call", call)
    got = write_board.write(replace_newer=True, poll_s=0)
    assert calls[1] == ("/operation/board_write/start", {"params": {"replace_newer": True}})
    assert write_board.summary(got) == (True, "written and read back: calibration 5, ranges of 2 joints")
    refused = {"state": "done", "result": {"written": False, "reason": "the joint ranges on the board were measured "
                                           "later", "newer_on_board": "2026-11-27T10:00:00+00:00"}}
    ok, line = write_board.summary(refused)
    assert not ok and line.endswith("(--replace-newer replaces them)")
    differs = {"state": "done", "result": {"written": True, "confirmed": False, "sequence": 5,
                                           "board": {"sequence": 4, "ranges": []}}}
    assert write_board.summary(differs) == (False, "WRITTEN, BUT THE READ-BACK DIFFERS: the board holds calibration 4 "
                                                   "(wrote 5) and ranges of no joint")
    assert write_board.summary({"state": "error", "error": "the hand disconnected"}) == (
        False, "not written: the board write failed: the hand disconnected")


def test_the_board_write_says_stopped_e_stop_or_replaced_and_never_starts_with_torque_on(monkeypatch):
    """orca-ui ends a stopped operation done with detail "stopped" and no result, an E-STOP's as an
    error; only the write this started (its run_id) counts."""
    op = {"kind": "board_write", "run_id": "board_write-1"}
    cases = {"stopped: the board write was stopped before it wrote":
             {**op, "state": "done", "detail": "stopped", "result": None},
             "E-STOP: the emergency stop ended the board write before it wrote":
             {**op, "state": "error", "detail": "stopped (e-stop)", "error": "stopped (e-stop)"},
             "not written: another operation replaced the board write before it ended":
             {"kind": "calibrate", "run_id": "calibrate-2", "state": "running"}}
    for line, end in cases.items():
        _, call = console([{**op, "state": "stopping"}, end])
        monkeypatch.setattr(write_board, "call", call)
        assert write_board.summary(write_board.write(poll_s=0)) == (False, line)
    old = {"kind": "board_write", "run_id": "board_write-0", "state": "done", "result": {"written": True}}
    _, call = console([old, {**op, "state": "done", "detail": "stopped", "result": None}])
    monkeypatch.setattr(write_board, "call", call)
    assert not write_board.summary(write_board.write(poll_s=0))[0], "an earlier write's result is not this one's"
    calls, call = console([], torque=True)
    monkeypatch.setattr(write_board, "call", call)
    with pytest.raises(write_board.Refused, match="torque is on: turn torque off first"):
        write_board.write(poll_s=0)
    assert calls == [("/status", None)], "nothing started"


def test_a_check_plans_a_baseline_and_the_check_poses_of_the_held_out_set():
    """run_hand --check --dry: a run folder of its own naming the measurement, its steps listed, its
    poses the 12 check poses of the fixed held-out set at the shares of the ranges in force."""
    import yaml
    from visual_calibration.hand_model import description_root
    if description_root() is None:
        pytest.skip("the run plans need orcahand_description (ORCAHAND_DESCRIPTION)")
    folder = hand_store.hand_dir(HAND)
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": HAND, "model": "orcahand-right"}))
    from hand_study import protocols
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-10.0, 90.0]}}))
    of = measured()
    run, listed = run_hand.main(HAND, None, 0, "sam", "dynamixel", 1.0, None, True, check=True)
    assert listed and run != of and run_hand.is_check(run) and paths.run_info(run)["check_of"] == str(of)
    spec, _ = run_hand.night_files(run)
    assert [s["name"] for s in spec["steps"]] == ["preflight", "snapshot", "N00-baseline", "mount", "C01-check", "check"]
    block = next(s for s in spec["steps"] if s["name"] == "C01-check")
    plan = json.loads((paths.Path(block["session"]) / "plan.json").read_text())
    in_force = protocols.roms_of(spec["rom_config"])
    assert in_force["index_mcp"] == [-10.0, 90.0] and spec["reference_config"].endswith("reference.yaml")
    assert block["poses"] == night_check.CHECK_POSES
    assert [c["id"] for c in plan["configs"]] == protocols.check_ids()
    assert [c["q"] for c in plan["configs"]] == [c["q"] for c in protocols.heldout(in_force, protocols.check_ids())]
    assert plan["mount"] == "pending" and spec["steps"][-1]["of"] == str(of)
    assert sum(s["minutes"] for s in spec["steps"]) <= 12
