"""The accuracy report on the held-out poses, which ranges are written, and whether a measurement
is accepted (scoring, quick.check, night.accuracy)."""
import json

import numpy as np
import pytest

from hand_study import paths, scoring
from hand_study.configs import JOINTS


def rows(errs: dict[str, list[float]], n: int) -> list[dict]:
    """n held-out rows whose measured angle is the prediction (motor 0 -> 0°) plus errs[j][i]."""
    return [{"id": f"v{i}", "motor": {j: 0.0 for j in JOINTS}, "split": {},
             "measured": {j: errs.get(j, [0.5] * n)[i] for j in JOINTS}} for i in range(n)]


class Line:
    """hardstops.Linear stand-in: predicts `off[j]` for every motor position."""

    def __init__(self, off=None):
        self.off = off or {}

    def joint(self, j, m):
        return self.off.get(j, 0.0)


def test_the_report_has_n_median_and_a_95_range_and_is_the_same_every_time():
    rng = np.random.default_rng(3)
    E = rng.normal(0, 2.0, size=(24, len(JOINTS)))
    E[0, 0] = np.nan
    a, b = scoring.summary(E), scoring.summary(E)
    assert a == b and a["poses"] == 24 and a["values"] == 24 * len(JOINTS) - 1
    assert a["range95"][0] < a["rms"] < a["range95"][1] and a["median"] < a["rms"]
    assert a["joints"]["wrist"]["n"] == 23 and set(a["joints"]) == set(JOINTS)


def test_the_fit_is_written_unless_clearly_worse_overall_and_per_joint(monkeypatch):
    n = 24
    noise = list(np.random.default_rng(1).normal(0, 1.0, n))
    R = R0 = rows({"ring_pip": noise}, n)
    board = Line()
    fit = Line({"ring_pip": 4.0, "index_mcp": 0.1})          # ring_pip's fit 4° off on every pose: clearly worse
    c = scoring.choose(R, board, fit, ["ring_pip", "index_mcp"])
    assert set(c["keep"]) == {"ring_pip"} and c["worse"]["ring_pip"] >= scoring.CLEARLY_WORSE
    assert c["worse"]["index_mcp"] < scoring.CLEARLY_WORSE
    assert np.allclose(c["E_chosen"][:, JOINTS.index("ring_pip")], c["E_board"][:, JOINTS.index("ring_pip")])
    every = scoring.choose(R, board, Line({j: 3.0 for j in JOINTS}), list(JOINTS))
    assert set(every["keep"]) == set(JOINTS) and all("its fit" in w for w in every["keep"].values())
    # each joint a little worse (its squared error 0.08 deg² more on average): in most resamples, but by
    # ~0.04°, under MIN_EFFECT_DEG: noise, the fit is written (never mixed with the board's over it)
    d = 0.08 + np.random.default_rng(0).normal(0, 0.6, size=(n, len(JOINTS)))
    d -= d.mean(0) - 0.08
    f = np.sqrt(np.clip(1 + d, 0.01, None))
    R = [{"id": f"v{i}", "motor": {j: float(i) for j in JOINTS}, "split": {}, "measured": {j: 1.0 for j in JOINTS}}
         for i in range(n)]
    table = type("Table", (), {"joint": lambda self, j, m: 1.0 - f[int(m), JOINTS.index(j)]})()
    slight = scoring.choose(R, board, table, list(JOINTS))
    assert scoring.CLEARLY_WORSE <= slight["worse_overall"] and not slight["keep"]
    assert max(slight["effect"].values()) < scoring.MIN_EFFECT_DEG
    tiny = scoring.choose(rows({}, n), board, Line({"ring_pip": -0.1}), ["ring_pip"])      # 0.5° -> 0.6° on every pose
    assert tiny["worse"]["ring_pip"] >= scoring.CLEARLY_WORSE and not tiny["keep"], "worse in every resample, by 0.1°"
    monkeypatch.setattr(scoring, "MIN_JOINT_VALUES", 10 ** 6)        # no per-joint decision: the overall one
    overall = scoring.choose(R0, board, Line({j: 3.0 for j in JOINTS}), list(JOINTS))
    assert set(overall["keep"]) == set(JOINTS) and all("overall" in w for w in overall["keep"].values())
    better = scoring.choose(rows({j: [2.0] * n for j in JOINTS}, n), board, Line({j: 2.0 for j in JOINTS}), list(JOINTS))
    assert not better["keep"], "a fit better than the board's is written"


def test_a_measurement_is_failed_warned_or_accepted_by_its_held_out_rms_and_poses():
    s = {"poses": 24, "rms": 2.4}
    assert scoring.verdict(s, 26) == ("ok", None)
    assert scoring.verdict({**s, "rms": 3.2}, 26)[0] == "warn"
    state, why = scoring.verdict({**s, "rms": 3.6}, 26)
    assert state == "fail" and "3.60° is above 3.5°" in why
    state, why = scoring.verdict({**s, "poses": 19}, 26)
    assert state == "fail" and "only 19 of the 26 held-out poses" in why


def test_the_accuracy_step_keeps_the_board_s_range_where_the_fit_is_clearly_worse_and_fails_a_bad_run(
        tmp_path, monkeypatch):
    from hand_study import hardstops, night, quick
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    (tmp_path / "proposed").mkdir()
    stops = {j: {"old": [0.0, 90.0], "new": [0.0, 90.0], "identifiable": True} for j in JOINTS}
    stops["ring_pip"]["new"] = [5.0, 95.0]
    fit = {"run": "q1", "sessions": ["t-N07-short"], "stops": stops,
           "joint_ranges": {"recorded": list(JOINTS), "path": "/h/joint_ranges.yaml"}}
    paths.write_json(tmp_path / "proposed" / "hardstops.json", fit)
    staged = {}
    monkeypatch.setattr(hardstops, "record_ranges", lambda hand, st, source, before=None, stage=None:
                        staged.update(st=st, source=source) or {"recorded": sorted(st), "path": "/h/joint_ranges.yaml"})
    monkeypatch.setattr(hardstops, "ranges_before", lambda run: None)
    monkeypatch.setattr(hardstops, "measured_by", lambda: "camera rig r1, run q")
    verdict = {"rms": 2.0}

    def check(val, run, st, recorded):
        return {"n": 24, "report": {k: {"rms": verdict["rms"], "poses": 24, "values": 400, "median": 1.0,
                                        "range95": [1.5, 2.5]} for k in ("board", "fit", "chosen")},
                "kept": {"ring_pip": "its fit is worse than the board's range in 99% of resamples"},
                "verdict": "ok" if verdict["rms"] < 3 else "fail", "why": None if verdict["rms"] < 3 else "too high"}
    monkeypatch.setattr(quick, "check", check)
    n = night.Night.__new__(night.Night)
    n.spec, lines = {"hand": "ser-0001"}, []
    n.log, n.note = lines.append, lambda t: None
    n.wait_for_solves = lambda sessions, what: None
    n.accuracy({"run": "q1", "from": str(tmp_path / "t-N08-V")})
    out = json.loads((tmp_path / "proposed" / "hardstops.json").read_text())
    assert out["stops"]["ring_pip"]["new"] == [0.0, 90.0] and out["stops"]["ring_pip"]["fit"] == [5.0, 95.0]
    assert staged["st"]["ring_pip"]["new"] == [0.0, 90.0] and "sessions t-N07-short" in staged["source"]
    acc = json.loads((tmp_path / "proposed" / "accuracy.json").read_text())
    assert acc["joint_ranges"]["path"] and "board's range kept for ring_pip" in lines[-1]
    assert "on 24 poses (400 values)" in lines[-1] and "95 % range 1.5-2.5" in lines[-1]
    verdict["rms"] = 3.7
    with pytest.raises(night.Abort, match="not accepted: too high"):
        n.accuracy({"run": "q1", "from": str(tmp_path / "t-N08-V")})


def test_quick_check_scores_the_board_the_fit_and_what_is_written(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops, quick
    n = 22
    R = rows({"ring_pip": [0.3] * n}, n)
    for r in R:
        r["rms_px"] = 5.0
    monkeypatch.setattr(analysis, "rows", lambda sessions: R)
    monkeypatch.setattr(hardstops, "Linear", lambda run, rom=None: Line({"ring_pip": 4.0} if rom and rom["ring_pip"] == [5.0, 95.0] else {}))
    stops = {j: {"old": [0.0, 90.0], "new": [0.0, 90.0], "identifiable": True} for j in JOINTS}
    stops["ring_pip"]["new"] = [5.0, 95.0]
    val = tmp_path / "t-N08-V"
    val.mkdir()
    (val / "plan.json").write_text(json.dumps({"configs": [{"id": f"v{i}"} for i in range(26)]}))
    res = quick.check(val, "q1", stops)
    assert list(res["kept"]) == ["ring_pip"] and res["planned"] == 26 and res["verdict"] == "ok"
    assert res["report"]["fit"]["joints"]["ring_pip"]["rms"] == pytest.approx(3.7)
    assert res["report"]["chosen"]["joints"]["ring_pip"]["rms"] == pytest.approx(0.3)
    assert res["after"]["ring_pip"]["rms"] == pytest.approx(0.3), "after: the ranges written"
    assert res["report"]["chosen"]["poses"] == n and res["report"]["chosen"]["values"] == n * len(JOINTS)
    assert res["joint_warn"] == {} and res["check_poses"] == {}, "no check pose among v0..v21"


def test_a_joint_above_its_own_warn_level_warns_and_leaves_the_verdict_alone():
    n = 22
    level = scoring.JOINT_WARN_DEG["wrist"]
    s = scoring.summary(scoring.errors(rows({"wrist": [level + 0.5] * n}, n), lambda r, j: 0.0))
    assert scoring.joint_warnings(s) == {"wrist": {"rms": round(level + 0.5, 2), "level": level}}
    assert scoring.verdict(s, 26)[0] == "ok"
    assert scoring.JOINT_WARN_DEG["wrist"] < scoring.JOINT_WARN_DEG["pinky_mcp"]
