"""The coupled joint map fitted beside the hard stops: it recovers a hand that bends like the shared
shape, it is staged with the ranges, scored on the held-out block like them, kept joints fall back to
the board's line, and an archive with a map in force reads its angles through it."""
import json

import numpy as np
import pytest
import yaml
from orca_core import hand_store
from orca_core.joint_map import JointMap

from hand_study import hardstops, joint_map_fit, paths, quick
from hand_study.configs import JOINTS
from hand_study.mapping import HAND_MAP, LinearMap
from visual_calibration.rig_config import RigConfig

MODEL = "orcahand-right"
LIMITS = {m: [-1.0 + 0.1 * m, 1.5 + 0.1 * m] for m in range(1, 18)}


def _true_map(L, side: int = 1) -> JointMap:
    """A hand that bends exactly like the shared shape: per joint its own offset and gain on it (a
    left hand's lateral terms mirrored, as the shape says)."""
    shape = joint_map_fit.load_shape()
    mirror = set(shape["mirror"])
    k = {j: joint_map_fit.rest_share(L, j) for j in JOINTS}
    rng = np.random.default_rng(3)
    doc = {"format": 1, "kind": "coupled-hinge", "knots": k, "offsets": {}, "lin": {}, "hinge": {}}
    for j in JOINTS:
        lo, hi = L.rom[j]
        b = (hi - lo) * rng.uniform(0.9, 1.1)
        doc["offsets"][j] = float(rng.uniform(-3, 3))
        doc["lin"][j] = {j: b}
        for kind, p, g in (shape["joints"].get(j) or {}).get("shape") or []:
            part = doc["lin" if kind == "lin" else "hinge"].setdefault(j, {})
            sign = -1.0 if side < 0 and ((j in mirror) + (p in mirror)) % 2 else 1.0
            part[p] = part.get(p, 0.0) + b * g * sign
    return JointMap.from_doc(doc)


@pytest.fixture(params=["orcahand-right", "orcahand-left"])
def run_with_coupled_hand(request, orca_home, monkeypatch):
    model = request.param
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "calibration.yaml").write_text(yaml.safe_dump({"schema": 1, "motor_limits": LIMITS}))
    run = paths.new_run(RigConfig.load(rig_id="rig-1"), "ser-0001")
    calib = run / "calib_q1"
    calib.mkdir()
    (calib / "calibration.yaml").write_text((folder / "calibration.yaml").read_text())
    L = LinearMap.of_hand(folder, model)
    (calib / HAND_MAP).write_text(yaml.safe_dump({"hand": "ser-0001", "model": model, "joints": {
        j: {"motor": L.motor[j], "inverted": L.inverted[j], "rom": list(L.rom[j])} for j in L.joints}}))
    truth = _true_map(L, -1 if "left" in model else 1)
    session = run / "sessions" / "t-N07-short"
    ids = sorted(L.limits)
    joint_of = {L.motor[j]: j for j in L.joints}
    rng = np.random.default_rng(4)
    for k in range(80):
        s = rng.uniform(0.0, 1.0, len(JOINTS))
        if k < 34:                                       # sweeps: one joint moves, the rest at rest
            s = np.array([joint_map_fit.rest_share(L, j) for j in JOINTS])
            s[k % 17] = (k // 17) * 0.95 + 0.02
        pos = []
        for m in ids:
            j = joint_of[m]
            t = 1.0 - s[JOINTS.index(j)] if L.inverted[j] else s[JOINTS.index(j)]
            pos.append(L.limits[m][0] + t * (L.limits[m][1] - L.limits[m][0]))
        q = truth.angles(np.array([s[JOINTS.index(j)] for j in truth.joints]))
        measured = {j: float(q[truth.index[j]]) for j in JOINTS}
        assumed = L.joints_of(ids, pos)
        d = session / "configs" / f"p{k:02d}"
        d.mkdir(parents=True)
        b = {"motor_ids": ids, "motor_pos": pos, "motor_joint": [joint_of[m] for m in ids], "current_ma": [0.0] * 17}
        (d / "meta.json").write_text(json.dumps({"q": assumed, "before": b, "after": b, "views": [], "calibration": "q1"}))
        (d / "est.json").write_text(json.dumps({"joints": measured, "assumed": assumed, "std": {}, "rms_px": 5.0,
                                                "view_rms_px": [], "angles": []}))
    (session / "plan.json").write_text(json.dumps({"calibration": "q1"}))
    monkeypatch.setattr(paths, "STUDY", run)
    monkeypatch.setattr(hardstops, "STUDY", run)
    monkeypatch.setattr(hardstops, "OUT", run / "proposed")
    return run, session, folder, truth


def test_the_map_is_fitted_staged_and_scored_with_the_ranges(run_with_coupled_hand):
    run, session, folder, truth = run_with_coupled_hand
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    assert out["joint_map_linear"] == {}
    doc = hand_store.read_doc(run / "proposed" / "joint_ranges.yaml", "joint_ranges")
    fitted = JointMap.from_doc(doc["joint_map"])
    rng = np.random.default_rng(5)
    S = rng.uniform(0.0, 1.0, (200, len(truth.joints)))
    assert np.max(np.abs(fitted.angles(S) - truth.angles(S))) < 0.3, "the deviations' ridge costs a little"
    assert out["joint_ranges"]["map"]
    assert doc["joint_map"]["shape"] == joint_map_fit.load_shape()["id"] and "#" in doc["joint_map"]["shape"]
    # The ranges staged stay the straight-line fit (an older orca_core reads them alone); the map's
    # own ends are noted beside them.
    ends = joint_map_fit.ranges_at_stops(doc["joint_map"])
    assert all(doc["joint_roms"][j] == out["stops"][j]["new"] for j in doc["joint_roms"])
    assert all(out["stops"][j]["map_ends"] == ends[j] for j in doc["joint_roms"])

    # Scored on the same poses standing in for the held-out block: the map against the straight lines.
    rec = out["joint_ranges"]["recorded"]
    lines = quick.check(session, "q1", out["stops"], rec)
    mapped = quick.check(session, "q1", out["stops"], rec, joint_map=out["joint_map"])
    assert mapped["report"]["fit"]["rms"] < 0.3 < lines["report"]["fit"]["rms"]
    assert mapped["joint_map"] is not None and mapped["after"]["all"]["rms"] < 0.3
    # The same ranges as straight lines are scored beside the map; a run without a map has neither.
    assert mapped["after_lines"]["all"] == lines["after"]["all"]
    assert mapped["report_lines"]["rms"] == pytest.approx(lines["report"]["chosen"]["rms"])
    assert lines["after_lines"] is None and lines["report_lines"] is None


def test_a_kept_joint_gets_the_board_s_line_and_all_kept_drops_the_map(run_with_coupled_hand):
    run, session, folder, truth = run_with_coupled_hand
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    L = LinearMap(run / "calib_q1")
    kept = joint_map_fit.with_board_rows(out["joint_map"], L, {"index_mcp"})
    m = JointMap.from_doc(kept)
    i = m.index["index_mcp"]
    lo, hi = L.rom["index_mcp"]
    s = m.knots.copy()
    s[i] = 0.0
    assert m.angles(s)[i] == pytest.approx(lo)
    s[i] = 1.0
    assert m.angles(s)[i] == pytest.approx(hi)
    assert not kept["hinge"].get("index_mcp") and kept["lin"]["index_mcp"] == {"index_mcp": pytest.approx(hi - lo)}
    assert joint_map_fit.with_board_rows(out["joint_map"], L, set(JOINTS)) is None


def test_an_archive_with_a_map_in_force_reads_through_it(run_with_coupled_hand):
    run, session, folder, truth = run_with_coupled_hand
    calib = run / "calib_q1"
    L = LinearMap(calib)
    assert L.joint_map is None
    roms = {j: list(L.rom[j]) for j in JOINTS}
    hand_store.write_joint_ranges(calib, roms, source="t", joint_map=truth.doc)
    L = LinearMap(calib)
    assert L.joint_map is not None
    ids = sorted(L.limits)
    pos = [L.limits[m][0] + 0.3 * (L.limits[m][1] - L.limits[m][0]) for m in ids]
    got = L.joints_of(ids, pos)
    shares = {j: L.share(j, dict(zip(ids, pos))[L.motor[j]]) for j in JOINTS}
    want = truth.angles_of(shares)
    assert all(got[j] == pytest.approx(want[j]) for j in JOINTS)
    # A map measured with other ranges is not the hand's.
    hand_store.write_joint_ranges(calib, {**roms, "wrist": [roms["wrist"][0] + 5, roms["wrist"][1]]}, source="t",
                                  joint_map=truth.doc)
    assert LinearMap(calib).joint_map is None


def test_the_wrong_side_fits_worse_and_an_unknown_side_fits_no_map(run_with_coupled_hand, monkeypatch, tmp_path):
    run, session, folder, truth = run_with_coupled_hand
    R = hardstops.good(__import__("hand_study.analysis", fromlist=["rows"]).rows([session]))
    stops = hardstops.fit(R, "q1")
    right_side = joint_map_fit.side_of("q1")
    S = np.random.default_rng(8).uniform(0, 1, (200, len(truth.joints)))
    err = {}
    for side in (1, -1):
        monkeypatch.setattr(joint_map_fit, "side_of", lambda run, side=side: side)
        m = JointMap.from_doc(joint_map_fit.fit(R, "q1", stops)["doc"])
        err[side] = float(np.max(np.abs(m.angles(S) - truth.angles(S))))
    assert err[right_side] < 0.3 < err[-right_side]
    monkeypatch.undo()
    monkeypatch.setattr(hardstops, "STUDY", tmp_path)
    (tmp_path / "calib_qx").mkdir()
    (tmp_path / "calib_qx" / HAND_MAP).write_text(yaml.safe_dump({"model": "orcahand"}))
    with pytest.raises(joint_map_fit.FitError, match="left or a right"):
        joint_map_fit.side_of("qx")


def test_what_is_staged_is_what_was_scored(run_with_coupled_hand):
    run, session, folder, truth = run_with_coupled_hand
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    rec = out["joint_ranges"]["recorded"]
    res = quick.check(session, "q1", out["stops"], rec, joint_map=out["joint_map"])
    staged = hardstops.keep_board(out, res["kept"], "ser-0001", joint_map=res["joint_map"])
    doc = hand_store.read_doc(run / "proposed" / "joint_ranges.yaml", "joint_ranges")
    assert JointMap.from_doc(doc["joint_map"]).doc == JointMap.from_doc(res["joint_map"]).doc
    assert staged["joint_map"] == res["joint_map"]
    # Every recorded joint kept on the board's: no map is written, and none staged.
    none = quick.check(session, "q1", out["stops"], [], joint_map=out["joint_map"])
    assert none["joint_map"] is None
    hardstops.keep_board(out, {j: "kept" for j in rec}, "ser-0001", joint_map=none["joint_map"])
    doc = hand_store.read_doc(run / "proposed" / "joint_ranges.yaml", "joint_ranges") \
        if (run / "proposed" / "joint_ranges.yaml").exists() else {}
    assert "joint_map" not in doc


def _shifted(doc: dict, joints, by: float) -> dict:
    return {**doc, "offsets": {j: v + (by if j in joints else 0.0) for j, v in doc["offsets"].items()}}


def test_a_map_is_written_whole_and_a_worse_one_leaves_the_map_in_force(run_with_coupled_hand):
    """With a map in force before the run, no joint of the new map is swapped for the board's: such a
    joint was judged against the map in force but written as the board range's straight line (run 5
    of hand-C: two joints kept, 1.96 deg fit alone -> 2.35 deg written). A new map clearly worse
    overall leaves the map in force, whole, with its ranges."""
    run, session, folder, truth = run_with_coupled_hand
    calib = run / "calib_q1"
    L = LinearMap(calib)
    # The map in force: off by 1.5 deg everywhere but index_mcp, which it gets right.
    in_force = _shifted(truth.doc, set(JOINTS) - {"index_mcp"}, 1.5)
    hand_store.write_joint_ranges(calib, {j: list(L.rom[j]) for j in JOINTS}, source="t", joint_map=in_force)
    assert LinearMap(calib).joint_map is not None
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    rec = out["joint_ranges"]["recorded"]
    # The new map better overall, clearly worse on index_mcp alone: before, index_mcp was kept and
    # written as the board range's straight line, worse than both maps there.
    one = _shifted(out["joint_map"], {"index_mcp"}, 2.5)
    res = quick.check(session, "q1", out["stops"], rec, joint_map=one)
    assert res["worse"]["index_mcp"] >= 0.9 and res["effect"]["index_mcp"] > 2.0
    assert res["kept"] == {} and res["joint_map"] == one
    assert res["report"]["chosen"]["rms"] == pytest.approx(res["report"]["fit"]["rms"])
    assert res["report"]["chosen"]["rms"] < res["report"]["board"]["rms"]
    # Every joint clearly off: the map in force stays, whole, with the board's ranges.
    bad = _shifted(out["joint_map"], set(JOINTS), 5.0)
    res = quick.check(session, "q1", out["stops"], rec, joint_map=bad)
    assert set(res["kept"]) == set(rec)
    assert JointMap.from_doc(res["joint_map"]).doc == JointMap.from_doc(in_force).doc
    assert res["report"]["chosen"]["rms"] == pytest.approx(res["report"]["board"]["rms"])
    staged = hardstops.keep_board(out, res["kept"], "ser-0001", joint_map=res["joint_map"])
    doc = hand_store.read_doc(run / "proposed" / "joint_ranges.yaml", "joint_ranges")
    assert all(doc["joint_roms"][j] == list(L.rom[j]) for j in rec)
    assert JointMap.from_doc(doc["joint_map"]).doc == JointMap.from_doc(in_force).doc
    assert staged["joint_map"] == res["joint_map"]


def test_a_map_in_force_is_not_replaced_by_one_whose_unrecorded_joints_are_worse(run_with_coupled_hand):
    """Joints the run did not record are written as the board's straight lines: with a map in force
    they are judged as written, so a new map that is worse there leaves the map in force."""
    run, session, folder, truth = run_with_coupled_hand
    calib = run / "calib_q1"
    L = LinearMap(calib)
    hand_store.write_joint_ranges(calib, {j: list(L.rom[j]) for j in JOINTS}, source="t", joint_map=truth.doc)
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    rec = out["joint_ranges"]["recorded"][:9]           # 8 joints not recorded: the board's lines there
    res = quick.check(session, "q1", out["stops"], rec, joint_map=out["joint_map"])
    assert set(res["kept"]) == set(rec), "judged on every joint, as written"
    assert JointMap.from_doc(res["joint_map"]).doc == JointMap.from_doc(truth.doc).doc
    assert res["report"]["chosen"]["rms"] == pytest.approx(res["report"]["board"]["rms"])


def test_straight_lines_in_force_keep_a_clearly_worse_joint_per_joint(run_with_coupled_hand):
    """With straight lines in force a joint is judged against its board line and written as that line,
    with or without a map fitted (a hand's first map)."""
    run, session, folder, truth = run_with_coupled_hand
    out = hardstops.main([session], "q1", hand_id="ser-0001")
    rec = out["joint_ranges"]["recorded"]
    stops = {j: ({**s, "new": [s["new"][0] + 8.0, s["new"][1] + 8.0]} if j == "index_mcp" else s)
             for j, s in out["stops"].items()}
    lines = quick.check(session, "q1", stops, rec)
    assert "index_mcp" in lines["kept"]
    off = _shifted(out["joint_map"], {"index_mcp"}, 6.0)
    first = quick.check(session, "q1", out["stops"], rec, joint_map=off)
    assert set(first["kept"]) == {"index_mcp"}
    L = LinearMap(run / "calib_q1")
    assert first["joint_map"] == joint_map_fit.with_board_rows(off, L, {"index_mcp"})
    assert first["report"]["chosen"]["rms"] < first["report"]["fit"]["rms"]


def test_new_fits_use_the_skin_shape_and_a_bones_map_still_names_its_shape():
    """The rig is skin only: new fits use the shape learned on the three hands' skin runs. The bones
    shape stays, its id unchanged, so a map fitted with it still names a shape kept here."""
    skin = joint_map_fit.load_shape()
    bones = joint_map_fit.load_shape(str(joint_map_fit.SHAPE_FILE.with_name("joint_map_shape_bones.yaml")))
    assert skin["shape"] == "map-best-skin-20261201" and skin["id"] != bones["id"]
    assert bones["id"] == "map-best-20261201#0998bf5227d0", "maps written before name this id"
    assert len(skin["provenance"]["runs"]) == 3 and "BiRefNet" in skin["provenance"]["references"]
    assert joint_map_fit.shape_by_id(bones["id"])["joints"] == bones["joints"]
    assert joint_map_fit.shape_by_id(skin["id"])["joints"] == skin["joints"]
    with pytest.raises(KeyError):
        joint_map_fit.shape_by_id("map-best-20261201#000000000000")
    # The same terms, only their weights learned again: a map's shape never changes what it may hold.
    terms = lambda s: {j: ([t[:2] for t in v.get("shape") or []], v.get("deviations")) for j, v in s["joints"].items()}
    assert terms(skin) == terms(bones) and skin["mirror"] == bones["mirror"] and skin["ridge"] == bones["ridge"]


def test_no_own_hinge_in_the_default_shape_is_below_its_floor():
    """The shape's own hinges are floored (its provenance's own_hinge_floor): a joint's slope below rest
    keeps at least 1 + floor of its gain, so the fits keep it in the map more often."""
    shape = joint_map_fit.load_shape()
    floor = shape["provenance"]["own_hinge_floor"]
    own = {j: g for j, ent in shape["joints"].items() for kind, p, g in ent.get("shape") or [] if kind == "hinge" and p == j}
    assert own and -1.0 < floor < 0.0
    assert all(g >= floor for g in own.values()), {j: g for j, g in own.items() if g < floor}
