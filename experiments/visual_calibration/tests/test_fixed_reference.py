"""Every hand run planned on a fixed reference (protocols): poses in joint angles over the model's
ranges, commanded at the same shares of the ranges in force (the same motor targets in every run),
the fixed held-out set, the training designs and the time a block takes."""
import json

import pytest
import yaml

from hand_study import paths, protocols, run_hand
from hand_study.configs import JOINTS


def motor(q: float, rom: tuple[float, float], m0: float = 100.0, m1: float = 900.0) -> float:
    """orca_core's linear map from a commanded angle to its motor target (hardstops.Linear.motor)."""
    lo, hi = rom
    return m0 + (q - lo) / (hi - lo) * (m1 - m0)


def test_the_same_share_of_a_range_is_the_same_motor_target_whatever_ranges_are_in_force():
    model = {"index_mcp": [-25.0, 100.0], "wrist": [-65.0, 35.0]}
    a = {"index_mcp": [-30.4, 98.3], "wrist": [-61.7, 38.7]}           # the ranges in force on one run
    b = {"index_mcp": [-12.0, 91.0], "wrist": [-70.0, 30.0]}           # and after a write
    q = {"index_mcp": 41.0, "wrist": -20.0}
    qa, qb = protocols.convert(q, model, a), protocols.convert(q, model, b)
    for j in q:
        assert motor(qa[j], a[j]) == pytest.approx(motor(q[j], model[j]), abs=1e-2)
        assert motor(qb[j], b[j]) == pytest.approx(motor(q[j], model[j]), abs=1e-2)
    assert protocols.convert(q, model, model) == q
    assert protocols.convert({"thumb_cmc": 3.0}, model, a) == {"thumb_cmc": 3.0}, "a joint without ranges is kept"


def test_the_held_out_set_is_fixed_and_commands_its_own_run_s_angles_under_its_ranges():
    doc = protocols.heldout_doc()
    ids = [c["id"] for c in doc["configs"]]
    assert len(ids) == len(set(ids)) == 26 and doc["version"] == 1 and set(doc["rom"]) == set(JOINTS)
    again = protocols.heldout(doc["rom"])         # the ranges it was commanded under on the rig: the same angles
    for c, r in zip(doc["configs"], again):
        assert r["q"] == pytest.approx(c["q"], abs=1e-3) and r["q_ref"] == c["q"] and r["ref"] == "heldout_v1"
        assert [v for v in r.get("via") or []] == [pytest.approx(v, abs=1e-3) for v in c.get("via") or []]
    other = {j: [lo - 3.0, hi + 5.0] for j, (lo, hi) in doc["rom"].items()}
    moved = protocols.heldout(other)
    for c, r in zip(doc["configs"], moved):
        for j in JOINTS:
            assert motor(r["q"][j], other[j]) == pytest.approx(motor(c["q"][j], doc["rom"][j]), abs=1e-2)


def test_the_short_design_takes_each_joint_at_its_low_end_two_thirds_and_high_end():
    d = protocols.design("short")
    assert d.sweep == (0.0, 2 / 3, 1.0) and d.random == 6
    assert [d.point_id("wrist", s) for s in d.sweep] == ["short-wrist-00", "short-wrist-02", "short-wrist-03"]
    assert protocols.design("full").sweep == (0.0, 1 / 3, 2 / 3, 1.0)
    assert d.point_id("wrist", 0.5) == "short-wrist-s050"
    with pytest.raises(SystemExit, match="no protocol 'lean'"):
        protocols.design("lean")


def test_the_time_a_block_takes_follows_its_stops():
    assert protocols.pose_seconds(4) == pytest.approx(18.0) and protocols.pose_seconds(5) == pytest.approx(22.0)
    assert protocols.minutes(58, 5) == 21 and protocols.minutes(0, 5) == 1


def test_a_measurement_plans_the_short_block_and_the_held_out_set_on_the_model_s_ranges():
    """run_hand --dry: the training block planned over the model's ranges and commanded at the same
    shares of the ranges in force, the fixed held-out set after it, the protocol in run.yaml."""
    from orca_core import hand_store, load_config
    from visual_calibration.hand_model import description_root
    if description_root() is None:
        pytest.skip("the run plans need orcahand_description (ORCAHAND_DESCRIPTION)")
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0001", "model": "orcahand-right"}))
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-10.0, 90.0]}}))
    run, _ = run_hand.main("ser-0001", None, 0, "sam", "dynamixel", 1.0, None, True)
    assert paths.run_info(run)["design"] == "short"
    from visual_calibration.hand_model import bundled_commit
    info = paths.run_info(run)
    assert info["hand_model"] == "skin" and info["orcahand_description"] == bundled_commit(), "the model the run fits"
    spec, _ = run_hand.night_files(run)
    assert spec["protocol"] == "short" and spec["reference_config"].endswith("reference.yaml")
    model = {j: list(map(float, r)) for j, r in load_config(model_name="orcahand-right")["joint_roms"].items()}
    assert protocols.roms_of(spec["reference_config"]) == model
    in_force = protocols.roms_of(spec["rom_config"])
    assert in_force["index_mcp"] == [-10.0, 90.0]
    steps = {s["name"]: s for s in spec["steps"]}
    assert list(steps) == ["preflight", "snapshot", "N00-baseline", "mount", "N07-short", "N08-V", "ranges", "accuracy"]
    train = json.loads((paths.Path(steps["N07-short"]["session"]) / "plan.json").read_text())
    held = json.loads((paths.Path(steps["N08-V"]["session"]) / "plan.json").read_text())
    ids = [c["id"] for c in train["configs"]]
    assert ids[0] == "open-0" and sum(i.startswith("short-random") for i in ids) == 6
    assert len(ids) + len(train["skipped"]) == 1 + 3 * len(JOINTS) + 6
    hi = next(c for c in train["configs"] if c["id"] == "short-index_mcp-03")
    assert hi["q_ref"]["index_mcp"] == model["index_mcp"][1] and hi["q"]["index_mcp"] == pytest.approx(90.0, abs=1e-3)
    two = next(c for c in train["configs"] if c["id"] == "short-index_mcp-02")
    assert motor(two["q"]["index_mcp"], in_force["index_mcp"]) == pytest.approx(
        motor(two["q_ref"]["index_mcp"], model["index_mcp"]), abs=1e-2)
    assert train["angles"] == [45.0, 112.5, 180.0, 225.0, 292.5], "5 stops, 292.5° kept"
    assert [c["id"] for c in held["configs"]] == [c["id"] for c in protocols.heldout_doc()["configs"]]
    assert steps["N07-short"]["minutes"] + steps["N08-V"]["minutes"] <= 35
