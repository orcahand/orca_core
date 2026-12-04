"""The quick visual recalibration of a hand: preflight (the hand named is the one
connected), its calibration archived from its folder, a baseline pose that fixes the mount, the
training block (protocols.DESIGNS: "short", each joint at 3 points + 6 random, or "full", 4 points
+ 6 random) and the fixed held-out set (protocols.heldout), with no tactile, Kapandji or SAC; then
the hard stops fitted on the training block staged as the hand's next joint_ranges.yaml (made its
own by run_hand once the run succeeded), and the accuracy on the held-out set with the board's
ranges and the fit's, which decides what is written and whether the run is accepted
(quick.check, proposed/accuracy.json).

The "hybrid" protocol takes the hybrid block (protocols.HYBRID, 13 poses) right after the baseline,
before the short training block, and a `compare` step after the ranges: the hard stops fitted on
each of protocols.COMPARE_FITS (N07, hybrid, both) scored on the same held-out set
(proposed/compare.json; nothing staged). The ranges written stay N07's unless STUDY_RANGES_FROM
names hybrid or hybrid+N07.

The "hybrid-short" protocol (the shortest): the baseline, the hybrid block, a training block of
N07-short's 6 random poses alone (protocols.RANDOM, block N07-random) and the held-out set; its
ranges come from the hybrid block and the random poses together (hybrid+random; STUDY_RANGES_FROM
may name hybrid), and its `compare` step scores hybrid and hybrid+random.

Plans are built over the model's ranges (STUDY_ROM_CONFIG: the run's reference config, set before
import) and commanded under the ranges in force (--in-force: the run's config), at the same share of
each range (protocols.to_ranges). hand_study.run_hand makes the run folder and both configs and
runs it all.

    STUDY_RUN=<run> STUDY_ROM_CONFIG=<bench>/reference.yaml \\
        python -m hand_study.night_quick TAG --run RUN --bench DIR --hand ID --in-force <bench>/config.yaml
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

from hand_study import protocols
from hand_study.configs import JOINTS, ROM
from hand_study.plan import SPARSE_ANGLES, STUDY, Builder


def blocks(protocol: str, in_force: dict) -> list[tuple[str, list[dict], list[dict], str | None]]:
    """(name, poses commanded under `in_force`, poses skipped, mount) of each block of the run: the
    baseline and the training block planned over the model's ranges (configs.ROM here), the held-out
    set from its file; a pose that collides on the model once converted is skipped."""
    reference = {j: list(map(float, ROM[j])) for j in JOINTS}
    base = Builder()
    base.add("zero", {}, kind="repeat", ref="open", side="start", visit=0)
    train_block, train_design = protocols.training_block(protocol)
    train = train_design.build()
    extra = protocols.extra_block(protocol)
    first = []
    if extra:                       # its own block before the training block
        b = extra[1].build()
        first = [(extra[0], protocols.to_ranges(b.out, reference, in_force, "model"), b.skipped, "pending")]
    out = []
    for name, planned, skipped, mount in (
            ("N00-baseline", protocols.to_ranges(base.out, reference, in_force, "model"), [], None), *first,
            (train_block, protocols.to_ranges(train.out, reference, in_force, "model"), train.skipped, "pending"),
            (protocols.HELDOUT_BLOCK, protocols.heldout(in_force), [], "pending")):
        kept, collide = protocols.collision_free(base, planned)
        out.append((name, kept, skipped + collide, mount))
    return out


def main(tag: str, run: str, bench: Path, motors: str, track_ma: float, hand: str, in_force_cfg: Path,
         protocol: str = protocols.DEFAULT) -> dict:
    assert os.environ.get("STUDY_ROM_CONFIG"), "set STUDY_ROM_CONFIG to the model's config (the planning frame)"
    in_force = protocols.roms_of(in_force_cfg)
    night = {"tag": tag, "hand": hand, "protocol": protocol, "runs": {"A": run, "B": run}, "angles": SPARSE_ANGLES,
             "bench": str(bench), "motors": motors, "track_ma": track_ma, "rom_config": str(in_force_cfg),
             "reference_config": os.environ["STUDY_ROM_CONFIG"],
             "steps": [{"name": "preflight", "kind": "preflight", "minutes": 1},
                       {"name": "snapshot", "kind": "snapshot", "run": run, "minutes": 1}], "sessions": []}
    for name, configs, skipped, mount in blocks(protocol, in_force):
        sdir = STUDY / "sessions" / f"{tag}-{name}"
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "plan.json").write_text(json.dumps(
            {"calibration": run, "part": name.split("-", 1)[1], "pilot": False, "angles": SPARSE_ANGLES,
             "mount": mount, "joints": JOINTS, "configs": configs, "skipped": skipped, "night": tag, "block": name,
             "closed_loop": False, "protocol": protocol}, indent=1))
        night["steps"].append({"name": name, "kind": "collect", "run": run, "session": str(sdir), "poses": len(configs),
                               "minutes": protocols.minutes(len(configs), len(SPARSE_ANGLES))})
        night["sessions"].append(str(sdir))
        if name == "N00-baseline":
            night["steps"].append({"name": "mount", "kind": "mount", "run": run, "from": str(sdir), "minutes": 2})

    def session(block: str) -> str:
        return str(STUDY / "sessions" / f"{tag}-{block}")
    fits = protocols.ranges_from(protocol)
    night["steps"].append({"name": "ranges", "kind": "ranges", "run": run, "minutes": 2,
                           "from": [session(b) for b in protocols.COMPARE_FITS[fits]]})
    if protocols.extra_block(protocol):     # each fit scored on the held-out set; never costs the run
        night["ranges_from"] = fits
        night["steps"].append({"name": "compare", "kind": "compare", "run": run, "minutes": 1,
                               "fits": {k: [session(b) for b in v] for k, v in protocols.compare_fits(protocol).items()},
                               "production": fits, "val": session(protocols.HELDOUT_BLOCK)})
    night["steps"].append({"name": "accuracy", "kind": "accuracy", "run": run, "minutes": 1,
                           "from": session(protocols.HELDOUT_BLOCK)})
    (STUDY / "night").mkdir(parents=True, exist_ok=True)
    (STUDY / "night" / f"{tag}.json").write_text(json.dumps(night, indent=1))
    return night


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("--run", required=True)
    p.add_argument("--bench", type=Path, required=True)
    p.add_argument("--hand", required=True, help="the hand's id (orca_core's hand store)")
    p.add_argument("--in-force", type=Path, required=True, help="the run's config: the ranges in force")
    p.add_argument("--protocol", default=protocols.DEFAULT, choices=protocols.PROTOCOLS)
    p.add_argument("--motors", default="feetech")
    p.add_argument("--track-ma", type=float, default=500.0)
    a = p.parse_args()
    n = main(a.tag, a.run, a.bench.expanduser(), a.motors, a.track_ma, a.hand, a.in_force.expanduser(), a.protocol)
    for s in n["steps"]:
        print(f"{s['name']:14s} {s.get('poses', ''):>4} poses {s['minutes']:4d} min")
