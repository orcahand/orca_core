"""The check after a write, per joint (scoring.check_joints, quick.in_force, night.check): 12 held-out
poses, each joint against the measurement's RMS on the same poses plus its margin (paired), checked
again once."""
import json

import numpy as np
import pytest

from hand_study import scoring
from hand_study.configs import JOINTS


def test_a_check_joint_is_compared_with_the_measurement_on_the_same_poses():
    E = np.full((12, len(JOINTS)), 1.0)
    R = np.full((12, len(JOINTS)), 1.0)
    E[:, JOINTS.index("ring_pip")] = 4.0
    E[:7, JOINTS.index("thumb_dip")] = np.nan                      # 5 values: not measured, never failed
    R[:7, JOINTS.index("pinky_abd")] = np.nan                      # 5 paired: no reference, never failed
    E[:3, JOINTS.index("wrist")] = 9.0                             # only where the measurement has none:
    R[:3, JOINTS.index("wrist")] = np.nan                          # left out of the paired RMS
    out = scoring.check_joints(E, R)
    assert out["ring_pip"]["state"] == "fail" and out["ring_pip"]["limit"] == round(1.0 + scoring.CHECK_MARGIN_DEG["ring_pip"], 2)
    assert out["wrist"]["state"] == "pass" and out["wrist"]["rms"] == 1.0 and (out["wrist"]["n"], out["wrist"]["n_check"]) == (9, 12)
    assert out["thumb_dip"]["state"] == "not measured" and out["pinky_abd"]["state"] == "no reference"
    assert set(scoring.CHECK_MARGIN_DEG) == set(JOINTS) == set(scoring.JOINT_WARN_DEG)
    assert min(scoring.CHECK_MARGIN_DEG.values()) == scoring.CHECK_MARGIN_DEG["wrist"]


class Line:
    """hardstops.Linear stand-in: index_mcp predicted 3.0 under the fitted range [5, 95] (or in force:
    `IN_FORCE`), 0.0 under the board's; every other joint 0.0."""
    IN_FORCE = False
    rom: dict = {}

    def __init__(self, run, rom=None):
        self.fitted = self.IN_FORCE if rom is None else rom["index_mcp"] == [5.0, 95.0]

    def joint(self, j, m):
        return 3.0 if j == "index_mcp" and self.fitted else 0.0


def test_the_check_s_reference_is_the_measurement_s_written_ranges_on_the_check_poses(tmp_path, monkeypatch):
    """The measurement wrote index_mcp's fit (3.0° better than the board's): the check's reference is
    that fit's RMS on the same poses (0°), so a check 2.5° off fails; the board's (3°) would pass it."""
    from hand_study import analysis, hardstops, protocols, quick
    ids = [c["id"] for c in protocols.heldout_doc()["configs"]]
    held = [{"id": i, "rms_px": 5.0, "motor": {j: 0.0 for j in JOINTS}, "split": {},
             "measured": {j: 3.0 if j == "index_mcp" else 0.2 for j in JOINTS}} for i in ids]
    stops = {j: {"old": [0.0, 90.0], "new": [0.0, 90.0], "identifiable": True} for j in JOINTS}
    stops["index_mcp"]["new"] = [5.0, 95.0]
    monkeypatch.setattr(hardstops, "Linear", Line)
    monkeypatch.setattr(analysis, "rows", lambda sessions: held)
    val = tmp_path / "t-N08-V"
    val.mkdir()
    measured = quick.check(val, "q1", stops)
    assert not measured["kept"] and set(measured["check_poses"]) == set(protocols.check_ids())
    assert measured["check_poses"]["v-open-a"]["index_mcp"] == 0.0
    check = [{**r, "measured": {**r["measured"], "index_mcp": 5.5}} for r in held if r["id"] in protocols.check_ids()]
    monkeypatch.setattr(analysis, "rows", lambda sessions: check)
    monkeypatch.setattr(Line, "IN_FORCE", True)
    res = quick.in_force(tmp_path / "C01-check", "c1", 10, measured)
    j = res["joints"]["index_mcp"]
    assert (j["reference"], j["rms"], j["n"], j["state"]) == (0.0, 2.5, 12, "fail") and res["failed"] == ["index_mcp"]
    assert res["joints"]["wrist"]["reference"] == 0.2 and res["joints"]["wrist"]["state"] == "pass"
    old = quick.in_force(tmp_path / "C01-check", "c1", 10, {k: v for k, v in measured.items() if k != "check_poses"})
    assert old["joints"]["index_mcp"]["state"] == "no reference" and old["ok"], "a measurement from before: no reference"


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
