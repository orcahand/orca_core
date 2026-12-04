"""How the hand moves with its calibration in force, on the camera check's poses (quick.steering): it
goes where it is told (photo minus commanded), it knows where it is (photo minus read), and the motors'
part (read minus commanded); each with its 95 % range. The other hands on the rig beside it
(run_hand.rig_steering)."""

import json
import os

import numpy as np
import pytest

from hand_study import quick, run_hand
from hand_study.configs import JOINTS


def rows(val, n=12, seed=1):
    """n poses: commanded 40° everywhere (the plan's 30°, the console's clamped target 40° in
    meta.json), motors read 39° (1° short), photos 39.5° but index_mcp 45° (5° over)."""
    rng = np.random.default_rng(seed)
    R = []
    for k in range(n):
        pid = f"p{k:02d}"
        d = val / "configs" / pid
        d.mkdir(parents=True)
        (d / "meta.json").write_text(json.dumps({"after": {"target": {j: 40.0 for j in JOINTS}}}))
        noise = rng.normal(0, 0.3)
        R.append({"id": pid, "rms_px": 5.0, "split": {}, "commanded": {j: 30.0 for j in JOINTS},
                  "motor": {j: 39.0 for j in JOINTS},
                  "measured": {j: (45.0 if j == "index_mcp" else 39.5) + noise for j in JOINTS}})
    return R


def test_steering_is_photo_minus_the_target_sent_reading_minus_the_motors_and_the_motors_part(tmp_path):
    val = tmp_path / "C01-check"
    R = rows(val)
    s = quick.steering(val, R, lambda r, j: r["motor"][j])
    st, rd, sh = s["steer"], s["read"], s["short"]
    # steering against the target sent (40), not the plan's pose (30)
    assert st["joints"]["wrist"]["rms"] == pytest.approx(0.5, abs=0.25)
    assert st["joints"]["index_mcp"]["rms"] == pytest.approx(5.0, abs=0.25)
    assert rd["joints"]["wrist"]["rms"] == pytest.approx(0.5, abs=0.25)
    assert sh["joints"]["wrist"]["rms"] == pytest.approx(1.0, abs=1e-6) and sh["joints"]["wrist"]["mean"] == -1.0
    assert s["worst"] == "index_mcp"
    for x in (st, rd, sh):
        lo, hi = x["range95"]
        assert lo <= x["rms"] <= hi and x["poses"] == 12
    lo, hi = st["joints"]["index_mcp"]["range95"]
    assert lo <= 5.0 <= hi + 0.3


def test_without_a_sent_target_the_plan_s_pose_is_the_command(tmp_path):
    val = tmp_path / "C01-check"
    R = rows(val, n=3)
    for r in R:
        (val / "configs" / r["id"] / "meta.json").write_text("{}")
    s = quick.steering(val, R, lambda r, j: r["motor"][j])
    assert s["steer"]["joints"]["wrist"]["rms"] == pytest.approx(9.5, abs=0.5)


class Line:
    def __init__(self, run, roms=None):
        self.rom = {j: (0.0, 90.0) for j in JOINTS}

    def joint(self, j, m):
        return m


def test_a_check_scores_steering_on_its_accuracy_s_cells_and_a_failing_one_never_changes_the_verdict(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops
    val = tmp_path / "C01-check"
    R = rows(val)
    monkeypatch.setattr(hardstops, "Linear", Line)
    monkeypatch.setattr(analysis, "rows", lambda sessions: R)
    res = quick.in_force(val, "c1", 10, None)
    st = res["steering"]
    assert st["worst"] == "index_mcp"
    assert st["read"]["rms"] == res["accuracy"]["all"]["rms"] and st["read"]["values"] == res["accuracy"]["all"]["n"]
    monkeypatch.setattr(quick, "steering", lambda *a: 1 / 0)
    broken = quick.in_force(val, "c1", 10, None)
    assert "ZeroDivisionError" in broken["steering"]["error"]
    assert {k: v for k, v in broken.items() if k not in ("steering", "verdict")} == \
        {k: v for k, v in res.items() if k not in ("steering", "verdict")}
    assert broken["verdict"]["state"] == res["verdict"]["state"] and broken["verdict"]["steer_scored"] is False


def test_a_joint_the_reading_cannot_score_or_the_command_lacks_is_left_out_of_every_number(tmp_path):
    val = tmp_path / "C01-check"
    R = rows(val)
    for r in R:                                         # one pose's command lacks ring_mcp
        if r["id"] == "p00":
            (val / "configs" / "p00" / "meta.json").write_text(json.dumps({"after": {"target": {j: 40.0 for j in JOINTS if j != "ring_mcp"}}}))
            r["commanded"] = {j: v for j, v in r["commanded"].items() if j != "ring_mcp"}

    def read(r, j):
        if j == "index_mcp":
            raise ValueError("uncalibrated")
        return r["motor"][j]
    s = quick.steering(val, R, read)
    assert "index_mcp" not in s["steer"]["joints"] and s["worst"] != "index_mcp"
    assert s["steer"]["values"] == s["read"]["values"] == s["short"]["values"] == 12 * 16 - 1
    assert s["steer"]["joints"]["ring_mcp"]["n"] == 11
    assert s["short"]["mean"] == -1.0


def test_the_worst_joint_has_enough_values(tmp_path):
    val = tmp_path / "C01-check"
    R = rows(val)
    for r in R[1:]:
        r["split"] = {"index_mcp": 99.0}                # index_mcp scored on one pose only
    s = quick.steering(val, R, lambda r, j: r["motor"][j])
    assert s["steer"]["joints"]["index_mcp"]["n"] == 1 and s["worst"] != "index_mcp"


def check(runs, hand, run, rms, ok=True, poses=12, doc=None, passed=None):
    f = runs / hand / run
    (f / "proposed").mkdir(parents=True)
    (f / "run.yaml").write_text(f"hand: {hand}\npassed: {str(ok if passed is None else passed).lower()}\n")
    d = doc if doc is not None else {"ok": ok, "steering": {"steer": {"rms": rms, "range95": [rms - 0.5, rms + 0.5], "poses": poses}}}
    if hand == "hand-c" and ok:
        d["steering"]["read"] = {"rms": 1.5}
        d["repeat"] = {"pairs": 3, "photo": {"rms": 0.9}, "same_side": True}
        d["steering"]["steer"]["joints"] = {"wrist": {"rms": 1.1, "n": 12}, "index_mcp": {"rms": 9.0, "n": 3}}
    (f / "proposed" / "check.json").write_text(json.dumps(d))
    return f


def test_the_other_hands_on_the_rig_beside_a_check_their_latest_passed_check_each(tmp_path, monkeypatch):
    from hand_study import paths
    # the check's verdict is check_outcome's (run.yaml here), not check.json's ok
    monkeypatch.setattr(run_hand, "check_outcome", lambda f: {"successful": paths.run_info(f).get("passed") is True})
    runs = tmp_path / "runs"
    me = check(runs, "hand-a", "20261201-120000", 3.5)
    check(runs, "hand-a", "20261130-120000", 9.0)               # this hand's own: never beside itself
    check(runs, "hand-b", "20261128-120000", 4.0)
    b2 = check(runs, "hand-b", "20261129-120000", 3.1)          # its latest by name ...
    os.utime(runs / "hand-b" / "20261128-120000" / "proposed" / "check.json", (2e9, 2e9))   # ... whatever the mtimes
    check(runs, "hand-c", "20261127-120000", 2.4)
    check(runs, "hand-c", "20261130-090000", 1.0, ok=False)     # failed: its earlier passed one stands
    check(runs, "hand-c", "20261130-100000", 1.0, passed=False)  # ok in check.json, failed by its outcome (differs)
    check(runs, "hand-d", "20261126-120000", 0.0, doc={"ok": True})    # scored before steering was
    check(runs, "hand-e", "20261126-130000", 2.0, poses=4)      # too few poses
    check(runs, "hand-f", "20261126-140000", 0.0, doc=[1, 2])   # not a check document
    (runs / "hand-g").mkdir()
    (runs / "hand-g" / "stray.txt").write_text("x")
    got = run_hand.rig_steering(me)
    assert [(h["hand"], h["rms"], h["run"]) for h in got] == [("hand-b", 3.1, b2.name), ("hand-c", 2.4, "20261127-120000")]
    assert got[0]["range95"] == [2.6, 3.6] and got[0]["poses"] == 12
    assert got[0]["read"] is None and got[0]["joints"] == {}, "parts and joints only when the check has them"
    assert got[1]["read"] == 1.5 and got[1]["joints"] == {"wrist": 1.1}, "a joint on too few values is left out"
    assert got[1]["worst"] == 1.1 and got[0]["worst"] is None, "its own least accurate joint"
    assert got[0]["repeat_same_side"] is False and got[1]["repeat_same_side"] is True, "repeats along one approach said"
    assert run_hand.rig_steering(tmp_path / "nowhere" / "x" / "y") == []


def test_adding_steering_to_an_old_check_and_never_to_a_rechecked_one(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops
    run = tmp_path / "run"
    val = run / "sessions" / "C01-check"
    R = rows(val)
    monkeypatch.setattr(hardstops, "Linear", Line)
    monkeypatch.setattr(analysis, "rows", lambda sessions: R)
    (run / "proposed").mkdir(parents=True)
    f = run / "proposed" / "check.json"
    f.write_text(json.dumps({"run": "c1", "val": "C01-check", "ok": True}))
    R.append({**R[0], "id": R[0]["id"] + "-again", "measured": {j: 0.0 for j in JOINTS}})   # never scored here
    st = quick.add_steering(run)
    assert st["steer"]["poses"] == 12
    assert st["worst"] == "index_mcp" and json.loads(f.read_text())["steering"]["worst"] == "index_mcp"
    f.write_text(json.dumps({"run": "c1", "val": "C01-check", "ok": True, "recheck": {"joints": ["x"]}}))
    with pytest.raises(SystemExit):
        quick.add_steering(run)
    assert "steering" not in json.loads(f.read_text())


def test_three_check_poses_are_taken_again_along_their_first_take_s_own_approach():
    from hand_study import night_check, protocols
    poses = [{"id": "v-open-a", "q": {j: 0.0 for j in JOINTS}, "via": [{j: -8.0 for j in JOINTS}]},
             {"id": "v-stop-middle_abd-lo", "q": {j: 0.0 for j in JOINTS}, "via": [{j: -8.0 for j in JOINTS}]}] + [
        {"id": f"v-p{k}", "q": {j: 10.0 * k for j in JOINTS}, "via": [{j: 10.0 * k - 8 for j in JOINTS}],
         "approach": "below 8", "via_ref": [{}]} for k in range(1, 10)]
    rep = night_check.repeat_poses(poses)
    assert [r["id"] for r in rep] == ["v-p1-again", "v-p5-again", "v-p9-again"]
    assert all(protocols.is_repeat(r["id"]) and r["approach"] == "below 8" and "via_ref" not in r for r in rep)
    for r in rep:
        first = next(c for c in poses if c["id"] == r["repeat_of"])
        assert r["q"] == first["q"] and r["via"] == first["via"], "the same via, then the same pose: one side"
        assert r["via"] is not first["via"] and r["via"][0] is not first["via"][0], "a copy, never the first take's own"
    assert rep[2]["repeat_of"] == "v-p9", "never the open hand nor a stop"
    # a pose whose via leaves a joint where it is (at its range's end) cannot say that joint's side: passed over
    poses[6]["via"] = [{**poses[6]["via"][0], "wrist": poses[6]["q"]["wrist"]}]
    assert [r["id"] for r in night_check.repeat_poses(poses)] == ["v-p1-again", "v-p6-again", "v-p9-again"]
    assert night_check.repeat_poses([{**c, "via": None} for c in poses]) == [], "no approach to repeat: no repeats"


def test_two_takes_are_on_the_same_side_only_when_every_joint_came_from_the_same_known_side():
    q = {"wrist": 10.0, "thumb_dip": 30.0}
    below = {"commanded": q, "via": [{"wrist": 2.0, "thumb_dip": 22.0}]}
    above = {"commanded": q, "via": [{"wrist": 18.0, "thumb_dip": 38.0}]}
    assert quick.approach_sides(below) == {"wrist": 1, "thumb_dip": 1}
    assert quick.approach_sides(above) == {"wrist": -1, "thumb_dip": -1}
    assert quick.same_side(below, dict(below)) and not quick.same_side(below, above)
    mixed = {"commanded": q, "via": [{"wrist": 2.0, "thumb_dip": 38.0}]}
    assert not quick.same_side(below, mixed), "one joint from the other side is enough"
    at = {"commanded": q, "via": [{"wrist": 10.0, "thumb_dip": 22.0}]}
    assert quick.approach_sides(at)["wrist"] == 0 and not quick.same_side(at, dict(at)), "a joint whose side is not known"
    assert not quick.same_side({"commanded": q}, {"commanded": q}), "no via: no side known"


def test_the_repeats_say_how_far_apart_the_hand_lands_and_never_count_in_the_check(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops
    val = tmp_path / "C01-check"
    R = rows(val)
    again = []
    for k, r in enumerate(R[:3]):
        rr = {**r, "id": r["id"] + "-again", "motor": {j: 39.5 for j in JOINTS},
              "measured": {j: v + (1.0 if k % 2 else -1.0) for j, v in r["measured"].items()}}
        again.append(rr)
    monkeypatch.setattr(hardstops, "Linear", Line)
    monkeypatch.setattr(analysis, "rows", lambda sessions: R)
    alone = quick.in_force(val, "c1", 10, None)
    monkeypatch.setattr(analysis, "rows", lambda sessions: R + again)
    res = quick.in_force(val, "c1", 10, None)
    rep = res.pop("repeat")
    assert res == alone, "the repeats change nothing of the check"
    assert rep["pairs"] == 3
    assert rep["photo"]["rms"] == pytest.approx(1.0) and rep["photo"]["joints"]["wrist"]["n"] == 3
    assert rep["read"]["rms"] == pytest.approx(0.5) and rep["read"]["mean"] == 0.5, "the second take minus the first"
    assert rep["photo"]["mean"] == pytest.approx(-1 / 3, abs=0.01)
    assert rep["by_pose"] == {"p00": pytest.approx(1.0), "p01": pytest.approx(1.0), "p02": pytest.approx(1.0)}
    assert rep["same_side"] is False, "no approach known: never said to be the same side"
    # both takes through the same via, every joint from below: the hand's repeatability
    via = [{j: 30.0 for j in JOINTS}]
    for r in R[:3] + again:
        r["via"], r["commanded"] = via, {j: 40.0 for j in JOINTS}
    monkeypatch.setattr(analysis, "rows", lambda sessions: R + again)
    assert quick.in_force(val, "c1", 10, None)["repeat"]["same_side"] is True
    again[1]["via"] = [{j: 50.0 for j in JOINTS}]           # one repeat from above (as until 2 Dec): backlash in it
    assert quick.in_force(val, "c1", 10, None)["repeat"]["same_side"] is False
    monkeypatch.setattr(analysis, "rows", lambda sessions: R + [{**again[0], "id": "nobody-again"}])
    assert quick.in_force(val, "c1", 10, None)["repeat"] == {"pairs": 0, "taken": 1}, "repeats taken, none paired: said so"


def test_a_measurement_s_results_carry_the_design_ranges_and_the_other_hands_latest_measured(tmp_path, monkeypatch):
    import yaml
    runs = tmp_path / "runs"

    def measured(hand, run, lo, ok=True):
        f = runs / hand / run
        (f / "proposed").mkdir(parents=True)
        (f / "run.yaml").write_text(f"hand: {hand}\n")
        (f / "proposed" / "hardstops.json").write_text(json.dumps({"stops": {"index_abd": {"new": [lo, 28.0]}, "wrist": {"new": [-50.0, 40.0]}}}))
        (f / "proposed" / "accuracy.json").write_text(json.dumps({"report": {"board": {"rms": 4.0}, "chosen": {"rms": 2.0}}}))
        (f / "ok").write_text("1" if ok else "0")
        return f
    me = measured("hand-a", "20261201-120000", -11.4)
    (me / "bench" / "orcahand-right").mkdir(parents=True)
    (me / "bench" / "orcahand-right" / "reference.yaml").write_text(yaml.safe_dump({"joint_roms": {"index_abd": [-22.07, 28.64]}}))
    measured("hand-b", "20261129-120000", -20.7)
    measured("hand-b", "20261130-120000", -5.0, ok=False)        # failed: its earlier one stands
    measured("hand-c", "20261128-120000", -19.3)
    (runs / "hand-d").mkdir()                                     # no runs
    monkeypatch.setattr(run_hand, "outcome", lambda f: {"successful": (f / "ok").read_text() == "1", "recorded": ["index_abd"]})
    monkeypatch.setattr(run_hand, "is_check", lambda f: False)
    assert run_hand.design_ranges(me) == {"index_abd": [-22.07, 28.64]}
    got = run_hand.rig_ranges(me)
    assert [(h["hand"], h["joints"]) for h in got] == [("hand-b", {"index_abd": [-20.7, 28.0]}), ("hand-c", {"index_abd": [-19.3, 28.0]})]
    assert (got[0]["before"], got[0]["after"]) == (4.0, 2.0)
    assert run_hand.design_ranges(tmp_path) == {} and run_hand.rig_ranges(tmp_path / "x" / "y" / "z") == []
