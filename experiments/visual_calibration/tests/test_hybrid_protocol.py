"""The hybrid protocol (protocols.HYBRID, night_quick, compare): its 13 poses, collision-free on
the planner's margins, the wrist rule, and the run it makes: baseline, hybrid block, N07-short,
held-out set, the ranges from N07 (or STUDY_RANGES_FROM) and both fits scored on the held-out set."""
import json

import numpy as np
import pytest
import yaml

from hand_study import paths, protocols
from hand_study.configs import JOINTS, ROM

FLEX = [f"{f}_{k}" for f in protocols.FOUR for k in ("mcp", "pip")]
# the v2 models' reference ranges (orca_core's packaged config, every v2 model the same): the frame a
# run plans in (run_hand.reference_config)
REFERENCE = {"wrist": (-64.46, 38.51), "thumb_cmc": (-40.86, 29.43), "thumb_abd": (-14.72, 53.97),
             "thumb_mcp": (-21.26, 103.93), "thumb_dip": (-12.57, 106.29), "index_abd": (-22.07, 28.64),
             "index_mcp": (-22.75, 103.69), "index_pip": (-9.01, 106.43), "middle_abd": (-28.6, 24.72),
             "middle_mcp": (-24.91, 100.0), "middle_pip": (-12.5, 106.93), "ring_abd": (-27.31, 21.48),
             "ring_mcp": (-23.74, 101.55), "ring_pip": (-12.8, 104.21), "pinky_abd": (-30.86, 27.76),
             "pinky_mcp": (-21.4, 100.76), "pinky_pip": (-12.62, 108.4)}


def described():
    from visual_calibration.hand_model import description_root
    if description_root() is None:
        pytest.skip("the plans need orcahand_description (ORCAHAND_DESCRIPTION)")


@pytest.fixture(scope="module")
def block():
    """The hybrid block built over the v2 reference ranges, as a run plans it (configs.ROM is the
    STUDY_ROM_CONFIG the plans are built under)."""
    described()
    saved = dict(ROM)
    ROM.update(REFERENCE)
    try:
        b = protocols.HYBRID.build()
        yield b, dict(ROM)
    finally:
        ROM.clear()
        ROM.update(saved)


def test_the_hybrid_block_is_13_poses_open_5_stop_covers_5_two_thirds_2_wrist(block):
    b, rom = block
    assert not b.skipped
    ids = [c["id"] for c in b.out]
    assert ids == ["hyb-open", *(f"hyb-stops-{k}" for k in range(1, 6)), "hyb-mid-index", "hyb-mid-middle",
                   "hyb-mid-ring", "hyb-mid-pinky-thumb", "hyb-mid-thumb-wrist", "hyb-wrist-hi", "hyb-wrist-lo"]
    assert all(v == 0.0 for v in b.out[0]["q"].values()), "the open hand"
    at = {(j, s) for c in b.out for j, s in (c.get("stops") or {}).items()}
    for c in b.out:
        for j, s in (c.get("stops") or {}).items():
            assert c["q"][j] == rom[j][0 if s == "lo" else 1]
    assert at == {(j, s) for j in JOINTS for s in ("lo", "hi")}, "every joint at each of its stops"
    cover = [(j, s) for c in b.out if c["kind"] == "stops" for j, s in c["stops"].items()]
    assert len(set(cover)) == 32 and len(cover) == 36, "the 32 non-wrist stops in 5 poses (4 abd stops twice)"
    mids = [c for c in b.out if c["kind"] == "mid"]
    assert sorted(j for c in mids for j in c["joints"]) == sorted(JOINTS), "each joint at two thirds once"
    for c in mids:
        for j in c["joints"]:
            assert c["q"][j] == pytest.approx(rom[j][0] + 2 / 3 * (rom[j][1] - rom[j][0]), abs=0.06)
    for c in b.out:                 # the joints not at a stop or at two thirds are at 0
        moved = set(c.get("stops") or {}) | set(c.get("joints") or [])
        if c["id"] == "hyb-wrist-lo":
            moved |= {j for j, v in c["q"].items() if v == protocols.WRIST_CURL_DEG}
        assert all(v == 0.0 for j, v in c["q"].items() if j not in moved), c["id"]


def flexed(q, rom, share):
    """Fingers with an mcp or pip at `share` of its range or beyond."""
    return sum(any(q[f"{f}_{k}"] >= rom[f"{f}_{k}"][0] + share * (rom[f"{f}_{k}"][1] - rom[f"{f}_{k}"][0]) - 0.1
                   for k in ("mcp", "pip")) for f in protocols.FOUR)


def test_at_most_two_fingers_flexed_at_a_stop_and_one_at_two_thirds(block):
    b, rom = block
    for c in b.out:
        assert flexed(c["q"], rom, 1.0) <= 2, c["id"]
        if c["kind"] == "mid":
            assert flexed(c["q"], rom, 0.6) <= 1, c["id"]


def test_every_pose_and_approach_keeps_the_planner_s_margins_on_the_printed_parts(block):
    b, _ = block
    for c in b.out:
        for q in (c["q"], *(c.get("via") or [])):
            gap, pair = b.c.clearance(q)
            assert gap >= 0, (c["id"], pair, gap)


def wrist_back(q, rom):
    return q.get("wrist", 0.0) <= rom["wrist"][0] + 0.25 * (rom["wrist"][1] - rom["wrist"][0])


def test_the_wrist_goes_fully_back_only_with_the_fingers_curled(block):
    """The overnight study: wrist back with the fingers out jammed the wrist. The wrist-back pose and its approach
    hold every finger joint at ~30°; it is reached by curling them first at wrist 0."""
    b, rom = block
    back = [(c["id"], q) for c in b.out for q in (c["q"], *(c.get("via") or [])) if wrist_back(q, rom)]
    assert [i for i, _ in back] == ["hyb-wrist-lo"]
    for _, q in back:
        assert all(q[j] >= 25.0 for j in FLEX), q
    lo = b.out[-1]
    assert lo["q"]["wrist"] == rom["wrist"][0]
    assert [v["wrist"] for v in lo["via"]] == [0.0] and all(lo["via"][0][j] == protocols.WRIST_CURL_DEG for j in FLEX)


def test_a_hybrid_run_takes_the_hybrid_block_before_n07_and_compares_both_fits(tmp_path, monkeypatch):
    """run_hand --dry --protocol hybrid: N00 baseline, hybrid block, N07-short, N08-V; the ranges fitted
    on N07 (production's), the compare step fitting N07, hybrid and both, scored on N08-V."""
    described()
    from orca_core import hand_store
    from hand_study import run_hand
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0001", "model": "orcahand-right"}))
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-10.0, 90.0]}}))
    monkeypatch.delenv(protocols.RANGES_ENV, raising=False)
    run, _ = run_hand.main("ser-0001", None, 0, "sam", "dynamixel", 1.0, None, True, protocol="hybrid")
    assert paths.run_info(run)["design"] == "hybrid"
    spec, _ = run_hand.night_files(run)
    steps = {s["name"]: s for s in spec["steps"]}
    assert list(steps) == ["preflight", "snapshot", "N00-baseline", "mount", "N06-hybrid", "N07-short", "N08-V",
                           "ranges", "compare", "accuracy"]
    session = {n: steps[n]["session"] for n in ("N06-hybrid", "N07-short", "N08-V")}
    assert spec["sessions"] == [steps["N00-baseline"]["session"], *session.values()], "the workers solve each block"
    assert steps["ranges"]["from"] == [session["N07-short"]] and spec["ranges_from"] == "N07"
    assert steps["compare"]["fits"] == {"N07": [session["N07-short"]], "hybrid": [session["N06-hybrid"]],
                                        "hybrid+N07": [session["N06-hybrid"], session["N07-short"]]}
    assert steps["compare"]["val"] == session["N08-V"] == steps["accuracy"]["from"]
    hyb = json.loads((paths.Path(session["N06-hybrid"]) / "plan.json").read_text())
    assert len(hyb["configs"]) == 13 and not hyb["skipped"] and hyb["mount"] == "pending"
    assert steps["N06-hybrid"]["poses"] == 13 and steps["N06-hybrid"]["minutes"] == 5
    in_force = protocols.roms_of(spec["rom_config"])
    c3 = next(c for c in hyb["configs"] if c["id"] == "hyb-stops-3")
    assert c3["q"]["index_mcp"] == pytest.approx(in_force["index_mcp"][1], abs=1e-3), "a stop is the end in force"
    for c in hyb["configs"]:                   # commanded under the ranges in force: the wrist rule holds
        for q in (c["q"], *(c.get("via") or [])):
            if wrist_back(q, in_force):
                assert c["id"] == "hyb-wrist-lo" and all(q[j] >= 25.0 for j in FLEX)
    train = json.loads((paths.Path(session["N07-short"]) / "plan.json").read_text())
    assert train["configs"][0]["id"] == "open-0" and len(train["configs"]) + len(train["skipped"]) == 1 + 3 * 17 + 6
    assert run_hand.STEP_LABELS["N06-hybrid"] and run_hand.STEP_LABELS["compare"]


def test_the_ranges_written_stay_n07_s_unless_told_and_the_default_protocol_is_unchanged(monkeypatch):
    from hand_study import run_hand
    assert protocols.ranges_from("hybrid", {}) == "N07"
    assert protocols.ranges_from("hybrid", {"STUDY_RANGES_FROM": "hybrid"}) == "hybrid"
    assert protocols.ranges_from("short", {"STUDY_RANGES_FROM": "hybrid"}) == "N07", "only a hybrid run has one"
    with pytest.raises(SystemExit, match="STUDY_RANGES_FROM='N08'"):
        protocols.ranges_from("hybrid", {"STUDY_RANGES_FROM": "N08"})
    assert protocols.design("hybrid") is protocols.DESIGNS["short"] and protocols.PROTOCOLS == ["full", "hybrid", "hybrid-short", "short"]
    monkeypatch.delenv("STUDY_PROTOCOL", raising=False)
    assert run_hand.parser().parse_args([]).protocol == "short", "the console's run as before"
    monkeypatch.setenv("STUDY_PROTOCOL", "hybrid")
    assert run_hand.parser().parse_args([]).protocol == "hybrid", "the console restarted with it"
    assert run_hand.parser().parse_args(["--protocol", "short"]).protocol == "short"


def test_the_ranges_step_trains_on_the_hybrid_block_when_told(tmp_path, monkeypatch):
    """night_quick with STUDY_RANGES_FROM=hybrid (the spec only: the plans are the same)."""
    described()
    from hand_study import night_quick
    monkeypatch.setattr(night_quick, "STUDY", tmp_path)
    monkeypatch.setattr(night_quick, "blocks", lambda protocol, in_force: [
        (n, [], [], None) for n in ("N00-baseline", protocols.HYBRID_BLOCK, protocols.TRAINING_BLOCK, protocols.HELDOUT_BLOCK)])
    cfg = tmp_path / "config.yaml"
    cfg.write_text(yaml.safe_dump({"joint_roms": {j: list(r) for j, r in REFERENCE.items()}}))
    monkeypatch.setenv("STUDY_ROM_CONFIG", str(cfg))
    monkeypatch.setenv(protocols.RANGES_ENV, "hybrid")
    spec = night_quick.main("t", "q1", tmp_path, "dynamixel", 500.0, "ser-0001", cfg, "hybrid")
    steps = {s["name"]: s for s in spec["steps"]}
    assert steps["ranges"]["from"] == [str(tmp_path / "sessions" / "t-N06-hybrid")]
    assert steps["compare"]["production"] == spec["ranges_from"] == "hybrid"
    monkeypatch.setenv(protocols.RANGES_ENV, "hybrid")
    short = night_quick.main("t2", "q1", tmp_path, "dynamixel", 500.0, "ser-0001", cfg, "short")
    assert [s["name"] for s in short["steps"]][-2:] == ["ranges", "accuracy"] and "ranges_from" not in short
    assert short["steps"][-2]["from"] == [str(tmp_path / "sessions" / "t2-N07-short")]


# -- the compare step ---------------------------------------------------------------------------

class Line:
    """hardstops.Linear stand-in: predicts `off[j]` for every motor position."""

    def __init__(self, off=None):
        self.off = off or {}

    def joint(self, j, m):
        return self.off.get(j, 0.0)


def held_out(n):
    rng = np.random.default_rng(5)
    return [{"id": f"v{i}", "session": "t-N08-V", "motor": {j: 0.0 for j in JOINTS}, "split": {}, "rms_px": 5.0,
             "measured": {j: float(rng.normal(0, 0.5)) for j in JOINTS}} for i in range(n)]


def test_compare_scores_each_block_s_fit_on_the_held_out_set_and_stages_nothing(tmp_path, monkeypatch):
    from hand_study import analysis, compare, hardstops
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    (tmp_path / "proposed").mkdir()
    val = tmp_path / "t-N08-V"
    val.mkdir()
    (val / "plan.json").write_text(json.dumps({"configs": [{"id": f"v{i}"} for i in range(24)]}))
    V = held_out(24)
    monkeypatch.setattr(analysis, "rows", lambda sessions: V if [s.name for s in sessions] == ["t-N08-V"]
                        else [{"session": s.name} for s in sessions])

    def fit(R, run):                            # the hybrid block's fit puts ring_pip 4° off
        stops = {j: {"old": [0.0, 90.0], "new": [0.0, 90.0], "n": len(R), "dropped": 0, "t_span": [0.0, 1.0],
                     "identifiable": True, "rms": 1.0} for j in JOINTS}
        if R[0]["session"] == "t-N06-hybrid":
            stops["ring_pip"]["new"] = [5.0, 95.0]
        return stops
    monkeypatch.setattr(hardstops, "fit", fit)
    monkeypatch.setattr(hardstops, "Linear", lambda run, rom=None: Line(
        {"ring_pip": 4.0} if rom and rom["ring_pip"] == [5.0, 95.0] else {}))
    monkeypatch.setattr(hardstops, "record_ranges", lambda *a, **k: pytest.fail("compare stages nothing"))
    res = compare.main({"N07": [str(tmp_path / "t-N07-short")], "hybrid": [str(tmp_path / "t-N06-hybrid")]},
                       val, "q1", "N07")
    out = json.loads((tmp_path / "proposed" / "compare.json").read_text())
    assert out == json.loads(json.dumps(res)) and out["n"] == 24 and out["production"] == "N07"
    n07, hyb = out["fits"]["N07"], out["fits"]["hybrid"]
    assert n07["sessions"] == ["t-N07-short"] and hyb["sessions"] == ["t-N06-hybrid"]
    assert hyb["report"]["fit"]["rms"] > n07["report"]["fit"]["rms"], "the 4° off fit scores worse"
    assert hyb["stops"]["ring_pip"]["new"] == [5.0, 95.0] and "ring_pip" in hyb["kept"]
    vs = hyb["vs_N07"]
    assert vs["d"] > 0 and vs["range95"][0] > 0 and vs["better"] == 0.0 and vs["joints"]["ring_pip"] > 3.0
    assert vs["joints"]["wrist"] == 0.0 and "vs_N07" not in n07
    line = compare.line(out)
    assert line.startswith("held-out RMS by training block (fit alone, deg, 24 poses): N07 ")
    assert "hybrid " in line and "ranges written from N07" in line
    assert not (tmp_path / "proposed" / "hardstops.json").exists() and not (tmp_path / "proposed" / "accuracy.json").exists()


def test_a_failed_compare_never_costs_the_run(tmp_path, monkeypatch):
    from hand_study import compare, night
    n = night.Night.__new__(night.Night)
    lines, notes = [], []
    n.log, n.note = lines.append, notes.append
    n.wait_for_solves = lambda sessions, what: None
    monkeypatch.setattr(compare, "main", lambda *a: (_ for _ in ()).throw(ValueError("no rows")))
    n.compare({"run": "q1", "fits": {"N07": ["a"]}, "val": "v", "production": "N07"})
    assert "compare FAILED (ValueError('no rows'))" in lines[0] and "the run goes on" in notes[0]
    monkeypatch.setattr(compare, "main", lambda *a: {"val": "t-N08-V", "n": 3, "production": "N07", "fits": {}})
    n.compare({"run": "q1", "fits": {"N07": ["a"]}, "val": "v", "production": "N07"})
    assert lines[-1].startswith("compare on t-N08-V: held-out RMS by training block")
