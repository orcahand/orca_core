"""The check after a write, per joint (scoring.check_joints, quick.in_force, night.check): 12 held-out
poses, each joint against the measurement's held-out accuracy plus its margin, checked again once."""
import json

import numpy as np
import pytest

from hand_study import scoring
from hand_study.configs import JOINTS


def test_a_check_joint_passes_within_its_margin_and_is_not_measured_without_values():
    E = np.full((12, len(JOINTS)), 1.0)
    E[:, JOINTS.index("ring_pip")] = 4.0
    E[:7, JOINTS.index("thumb_dip")] = np.nan                      # 5 values: not measured, never failed
    ref = {j: 1.0 for j in JOINTS}
    out = scoring.check_joints(E, {**ref, "pinky_abd": None})
    assert out["ring_pip"]["state"] == "fail" and out["ring_pip"]["limit"] == round(1.0 + scoring.CHECK_MARGIN_DEG["ring_pip"], 2)
    assert out["wrist"]["state"] == "pass" and out["thumb_dip"]["state"] == "not measured"
    assert out["pinky_abd"]["state"] == "no reference"
    assert set(scoring.CHECK_MARGIN_DEG) == set(JOINTS)
    assert min(scoring.CHECK_MARGIN_DEG.values()) == scoring.CHECK_MARGIN_DEG["wrist"]


def test_a_joint_over_its_limit_is_checked_again_and_fails_only_twice(tmp_path, monkeypatch):
    from hand_study import collect, hardstops, night, quick
    val = tmp_path / "C01-check"
    ids = [f"p{k}" for k in range(12)]
    (val / "configs").mkdir(parents=True)
    (val / "plan.json").write_text(json.dumps({"configs": [{"id": i, "q": {}} for i in ids]}))

    def shoot(session, limit=None, log=print):
        for i in ids:
            (session / "configs" / i).mkdir(parents=True, exist_ok=True)
            (session / "configs" / i / "meta.json").write_text("{}")
    shoot(val)
    looks = []
    second = {"ring_pip": "pass", "pinky_mcp": "fail"}

    def in_force(val_, run, min_solved, m):
        looks.append(1)
        joints = {j: {"rms": 1.0, "limit": 2.0, "state": "pass"} for j in JOINTS}
        if len(looks) == 1:
            joints["ring_pip"] = joints["pinky_mcp"] = {"rms": 3.0, "limit": 2.0, "state": "fail"}
        else:
            joints["ring_pip"] = {"rms": 1.5, "limit": 2.0, "state": second["ring_pip"]}
            joints["pinky_mcp"] = {"rms": 2.5, "limit": 2.0, "state": second["pinky_mcp"]}
            joints["wrist"] = {"rms": 9.0, "limit": 2.0, "state": "fail"}     # not re-scored: it passed first
        failed = [j for j, d in joints.items() if d["state"] == "fail"]
        return {"n": 12, "n_all": 12, "poses": 12, "min_solved": min_solved, "unsolved": [], "joints": joints,
                "failed": failed, "not_measured": [], "ok": not failed, "accuracy": {"all": {"rms": 1.2, "max": 3.0}},
                "measured_after": None, "differs": []}
    monkeypatch.setattr(quick, "in_force", in_force)
    monkeypatch.setattr(collect, "run", shoot)
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    n = night.Night.__new__(night.Night)
    n.log = lambda msg: None
    n.wait_for_solves = lambda sessions, what: None
    with pytest.raises(night.Abort, match="pinky_mcp 2.5° over its limit 2.0° \\(first 3.0°\\)"):
        n.check({"name": "check", "kind": "check", "run": "c1", "from": str(val)})
    res = json.loads((tmp_path / "proposed" / "check.json").read_text())
    assert res["failed"] == ["pinky_mcp"] and res["recheck"]["passed"] == ["ring_pip"] and not res["ok"]
    assert res["joints"]["wrist"]["state"] == "pass" and len(looks) == 2
    assert (val / "retakes" / "p0-recheck" / "meta.json").exists(), "the first photos kept"
    looks.clear()
    second["pinky_mcp"] = "pass"
    shoot(val)
    first_look = (val / "retakes" / "p0-recheck" / "meta.json").stat().st_mtime_ns
    n.check({"name": "check", "kind": "check", "run": "c1", "from": str(val)})
    res = json.loads((tmp_path / "proposed" / "check.json").read_text())
    assert res["ok"] and res["failed"] == [] and res["recheck"]["passed"] == ["ring_pip", "pinky_mcp"]
    assert (val / "retakes" / "p0-recheck-2" / "meta.json").exists(), "a re-run's recheck beside the first, not in it"
    assert (val / "retakes" / "p0-recheck" / "meta.json").stat().st_mtime_ns == first_look
    assert not (val / "retakes" / "p0-recheck" / "p0").exists() and res["attempts"]["p0"] == 1


def test_a_joint_the_recheck_cannot_measure_is_not_measured_not_failed(tmp_path, monkeypatch):
    from hand_study import collect, hardstops, night, quick
    val = tmp_path / "C01-check"
    ids = [f"p{k}" for k in range(12)]
    (val / "configs").mkdir(parents=True)
    (val / "plan.json").write_text(json.dumps({"configs": [{"id": i, "q": {}} for i in ids]}))

    def shoot(session, limit=None, log=print):
        for i in ids:
            (session / "configs" / i).mkdir(parents=True, exist_ok=True)
            (session / "configs" / i / "meta.json").write_text("{}")
    shoot(val)
    looks = []

    def in_force(val_, run, min_solved, m):
        looks.append(1)
        joints = {j: {"rms": 1.0, "limit": 2.0, "state": "pass"} for j in JOINTS}
        joints["thumb_dip"] = {"n": 3, "rms": None, "state": "not measured"}
        joints["ring_pip"] = ({"n": 12, "rms": 3.0, "limit": 2.0, "state": "fail"} if len(looks) == 1
                              else {"n": 4, "rms": 1.0, "state": "not measured"})
        failed = [j for j, d in joints.items() if d["state"] == "fail"]
        return {"n": 12, "n_all": 12, "poses": 12, "min_solved": min_solved, "unsolved": [], "joints": joints,
                "failed": failed, "not_measured": [j for j, d in joints.items() if d["state"] == "not measured"],
                "ok": not failed, "accuracy": {"all": {"rms": 1.2, "max": 3.0}}, "measured_after": None, "differs": []}
    monkeypatch.setattr(quick, "in_force", in_force)
    monkeypatch.setattr(collect, "run", shoot)
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    n = night.Night.__new__(night.Night)
    n.log = lambda msg: None
    n.wait_for_solves = lambda sessions, what: None
    n.check({"name": "check", "kind": "check", "run": "c1", "from": str(val)})
    res = json.loads((tmp_path / "proposed" / "check.json").read_text())
    assert res["ok"] and res["failed"] == [] and res["not_measured"] == ["thumb_dip", "ring_pip"]
    assert res["recheck"]["not_measured"] == ["ring_pip"] and res["recheck"]["passed"] == []
    assert res["joints"]["ring_pip"]["first"]["rms"] == 3.0 and len(looks) == 2
