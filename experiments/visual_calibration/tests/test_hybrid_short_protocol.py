"""The hybrid-short protocol (protocols.TRAINING, night_quick): the baseline, the hybrid block, a
training block of N07-short's 6 random poses alone, the held-out set; the ranges from hybrid+random,
the compare step on hybrid and hybrid+random. The random poses are N07-short's own (the same
generator, seed and checks) and the other protocols plan what they planned before."""
import json

import pytest
import yaml

from hand_study import paths, protocols
from hand_study.configs import JOINTS, ROM

from test_hybrid_protocol import REFERENCE, described

# a hand's ranges in force a few degrees off the reference (the poses are converted and re-checked)
IN_FORCE = {j: [lo - 3.0, hi + 4.0] if k % 2 else [lo + 2.0, hi - 2.5] for k, (j, (lo, hi)) in enumerate(REFERENCE.items())}


@pytest.fixture
def reference():
    """configs.ROM as a run plans in it (STUDY_ROM_CONFIG: the v2 reference ranges)."""
    described()
    saved = dict(ROM)
    ROM.update(REFERENCE)
    try:
        yield {j: list(map(float, ROM[j])) for j in JOINTS}
    finally:
        ROM.clear()
        ROM.update(saved)


def blocks(protocol, in_force):
    from hand_study import night_quick
    return {name: (kept, skipped, mount) for name, kept, skipped, mount in night_quick.blocks(protocol, in_force)}


def test_the_random_block_is_n07_short_s_random_poses(reference):
    """Built alone: the same ids, poses, approach poses and skipped draws as N07-short's random part."""
    short = protocols.DESIGNS["short"].build()
    rnd = protocols.RANDOM.build()
    assert (protocols.RANDOM.seed, protocols.RANDOM.random, protocols.RANDOM.tag) == (33, 6, "short")
    assert rnd.out == [c for c in short.out if c["kind"] == "short-random"]
    assert [c["id"] for c in rnd.out] == [f"short-random-{k:03d}" for k in range(6)]
    assert rnd.skipped == [s for s in short.skipped if s["id"].startswith("short-random")]
    for c in rnd.out:                           # the planner's margins on the pose and its approach
        for q in (c["q"], *(c.get("via") or [])):
            assert rnd.c.clearance(q)[0] >= 0, c["id"]


@pytest.mark.parametrize("in_force", ["reference", "off"])
def test_commanded_under_the_ranges_in_force_they_are_still_n07_s(reference, in_force):
    """night_quick.blocks: converted to the ranges in force and collision-checked as N07-short's are;
    the hybrid block and the held-out set as the hybrid protocol commands them."""
    f = reference if in_force == "reference" else IN_FORCE
    hs, short, hyb = blocks("hybrid-short", f), blocks("short", f), blocks("hybrid", f)
    assert list(hs) == ["N00-baseline", "N06-hybrid", "N07-random", "N08-V"]
    kept, skipped, mount = hs["N07-random"]
    n07, n07_skipped, _ = short["N07-short"]
    assert kept == [c for c in n07 if c["kind"] == "short-random"] and mount == "pending"
    assert skipped == [s for s in n07_skipped if s["id"].startswith("short-random")]
    assert hs["N06-hybrid"] == hyb["N06-hybrid"] and hs["N08-V"] == short["N08-V"] == hyb["N08-V"]
    assert hs["N00-baseline"] == short["N00-baseline"]
    assert len(kept) == 6 and len(hs["N06-hybrid"][0]) == 13


def test_a_hybrid_short_run_s_blocks_ranges_and_compare(monkeypatch):
    """run_hand --dry --protocol hybrid-short: 46 poses (1 + 13 + 6 + 26); the ranges fitted on the
    hybrid block and the random poses, the compare step on hybrid and hybrid+random, on N08-V."""
    described()
    from orca_core import hand_store
    from hand_study import run_hand
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0001", "model": "orcahand-right"}))
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-10.0, 90.0]}}))
    monkeypatch.delenv(protocols.RANGES_ENV, raising=False)
    run, _ = run_hand.main("ser-0001", None, 0, "sam", "dynamixel", 1.0, None, True, protocol="hybrid-short")
    assert paths.run_info(run)["design"] == "hybrid-short"
    spec, _ = run_hand.night_files(run)
    steps = {s["name"]: s for s in spec["steps"]}
    assert list(steps) == ["preflight", "snapshot", "N00-baseline", "mount", "N06-hybrid", "N07-random", "N08-V",
                           "ranges", "compare", "accuracy"]
    collect = {n: steps[n]["poses"] for n in ("N00-baseline", "N06-hybrid", "N07-random", "N08-V")}
    assert collect == {"N00-baseline": 1, "N06-hybrid": 13, "N07-random": 6, "N08-V": 26}
    assert sum(collect.values()) == 46
    session = {n: steps[n]["session"] for n in ("N06-hybrid", "N07-random", "N08-V")}
    assert spec["sessions"] == [steps["N00-baseline"]["session"], *session.values()]
    assert steps["ranges"]["from"] == [session["N06-hybrid"], session["N07-random"]]
    assert spec["ranges_from"] == steps["compare"]["production"] == "hybrid+random"
    assert steps["compare"]["fits"] == {"hybrid": [session["N06-hybrid"]],
                                        "hybrid+random": [session["N06-hybrid"], session["N07-random"]]}
    assert steps["compare"]["val"] == session["N08-V"] == steps["accuracy"]["from"]
    rnd = json.loads((paths.Path(session["N07-random"]) / "plan.json").read_text())
    assert [c["id"] for c in rnd["configs"]] == [f"short-random-{k:03d}" for k in range(6)] and not rnd["skipped"]
    assert rnd["protocol"] == "hybrid-short" and rnd["mount"] == "pending" and rnd["block"] == "N07-random"
    assert run_hand.STEP_LABELS["N07-random"]


def test_its_ranges_come_from_hybrid_and_random_and_the_other_protocols_are_unchanged(monkeypatch):
    from hand_study import run_hand
    assert protocols.PROTOCOLS == ["full", "hybrid", "hybrid-short", "short"]
    assert protocols.ranges_from("hybrid-short", {}) == "hybrid+random"
    assert protocols.ranges_from("hybrid-short", {"STUDY_RANGES_FROM": "hybrid"}) == "hybrid"
    with pytest.raises(SystemExit, match="STUDY_RANGES_FROM='N07': one of hybrid, hybrid\\+random"):
        protocols.ranges_from("hybrid-short", {"STUDY_RANGES_FROM": "N07"})       # it has no N07
    # the others: the same training blocks, ranges and compare fits as before
    for p in ("short", "full", "hybrid"):
        assert protocols.training_block(p) == (protocols.TRAINING_BLOCK, protocols.DESIGNS["short" if p == "hybrid" else p])
        assert protocols.design(p).open
    assert protocols.ranges_from("hybrid", {}) == "N07" and protocols.ranges_from("short", {}) == "N07"
    with pytest.raises(SystemExit, match="STUDY_RANGES_FROM='hybrid\\+random': one of N07, hybrid, hybrid\\+N07"):
        protocols.ranges_from("hybrid", {"STUDY_RANGES_FROM": "hybrid+random"})
    assert protocols.compare_fits("hybrid") == {"N07": ("N07-short",), "hybrid": ("N06-hybrid",),
                                                "hybrid+N07": ("N06-hybrid", "N07-short")}
    assert protocols.compare_fits("short") == protocols.compare_fits("full") == {}
    assert protocols.design("hybrid-short") is protocols.RANDOM and protocols.extra_block("hybrid-short") == \
        protocols.extra_block("hybrid")
    monkeypatch.setenv("STUDY_PROTOCOL", "hybrid-short")
    assert run_hand.parser().parse_args([]).protocol == "hybrid-short", "the console restarted with it"
