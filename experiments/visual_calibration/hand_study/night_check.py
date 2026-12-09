"""The short camera check of a hand after its ranges were measured (and written to its board):
preflight (the hand named is the one connected), its calibration in force archived (the ranges
just measured, once the hand reconnected), a baseline pose that fixes the mount, and the 12 check
poses of the fixed held-out set (protocols.check_ids: chosen so every joint is exercised, in its low
and high quarter where the set has one), commanded under the ranges in force at the same shares of
the ranges as every measurement's held-out block (the same motor targets); then the hand's accuracy
on them per joint with the ranges in force, against the measurement's own RMS on the same poses with
the ranges it wrote plus a per-joint margin (paired: scoring.check_joints, quick.in_force,
proposed/check.json); fewer than CHECK_MIN_SOLVED of them collision-free there, it is not planned. A joint over its limit
is checked once more on new photos of the check poses; it fails the check only when it is over its
limit again. At its end REPEATS of the poses once more, along the first take's own approach (every
joint from the same side both times): how far apart the hand lands given the same command twice, its
repeatability (never in the verdict). About 10 minutes, about 20 when a joint is checked again. hand_study.run_hand --check makes the run folder and that config and
runs it all.

    STUDY_RUN=<run> STUDY_ROM_CONFIG=<bench>/reference.yaml \\
        python -m hand_study.night_check TAG --run RUN --bench DIR --hand ID --of MEASURED_RUN --in-force CFG
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

from hand_study import protocols
from hand_study.configs import JOINTS, ROM
from hand_study.plan import SPARSE_ANGLES, STUDY, Builder

CHECK_POSES = 12                # protocols.check_ids
CHECK_MIN_SOLVED = 10           # fewer solved well (after the retake), the check cannot tell: it fails
CHECK_RETAKES = 1               # a pose not solved well is photographed again (same target), at most this often
RECHECKS = 1                    # a joint over its limit: every check pose photographed again, the joint scored again

VALIDATION = protocols.HELDOUT_BLOCK    # the measurement's held-out block (night_quick)
REPEATS = 3                     # check poses taken a second time, the same way: how far apart the two landings are


def check_block(in_force: dict) -> tuple[list[dict], list[dict]]:
    """The check poses commanded under the ranges in force, and those that collide there (skipped).
    Fewer than CHECK_MIN_SOLVED left: the check could never pass, so it is not planned (SystemExit)."""
    b = Builder()
    poses, skipped = protocols.collision_free(b, protocols.heldout(in_force, ids=protocols.check_ids()))
    if len(poses) < CHECK_MIN_SOLVED:
        raise SystemExit(f"the check cannot be planned: {len(skipped)} of its {len(poses) + len(skipped)} poses "
                         f"collide under the ranges in force ({', '.join(c['id'] for c in skipped)}), "
                         f"{len(poses)} left (needs {CHECK_MIN_SOLVED})")
    return poses, skipped


def repeat_poses(poses: list[dict]) -> list[dict]:
    """REPEATS of the check poses (spread over the block) once more, at its end, along the first
    take's own approach: the same via pose, then the pose, so every joint comes from the same side
    both times and the two landings differ by the hand's repeatability alone, not its backlash (the
    two sides differ by up to 9 deg at the motor on thumb_dip, measured overnight on
    2 Dec; before this the repeat came from above, and measured that). Only a pose
    whose approach moves every joint qualifies (a joint whose via is at its target would come from
    wherever the pose before left it); the open hand and the stop poses are left out by their ids (the
    open hand says little about landing; at a stop the first take could not come from below). The via
    is the one the first take was commanded through, collision-free there, so nothing new is planned.
    The command comes from the same side; where a joint's backlash is wider than the via's 8° (thumb_dip
    at the motor), its landing can still depend on the pose before the via, which differs between the
    takes: the end page's wider thumb_dip levels allow for it. Ids end in protocols.REPEAT_TAG; they
    never count in the check's accuracy or verdict."""
    def every_joint_moves(c):
        via = (c.get("via") or [None])[-1]
        return bool(via) and all(abs(float(v) - float(via.get(j, v))) > 1e-6 for j, v in c["q"].items())
    bent = [c for c in poses if "open" not in c["id"] and "stop" not in c["id"] and every_joint_moves(c)]
    if len(bent) < REPEATS:
        return []
    spread = [round(i * (len(bent) - 1) / (REPEATS - 1)) for i in range(REPEATS)]
    out = []
    for c in [bent[i] for i in spread]:
        r = {k: v for k, v in c.items() if k != "via_ref"}
        r.update({"id": c["id"] + protocols.REPEAT_TAG, "via": [dict(v) for v in c["via"]],
                  "approach": c.get("approach") or "its first take's", "repeat_of": c["id"]})
        out.append(r)
    return sorted(out, key=lambda r: [p["id"] for p in poses].index(r["repeat_of"]))


def main(tag: str, run: str, bench: Path, motors: str, track_ma: float, hand: str, of: str, in_force_cfg: Path) -> dict:
    assert os.environ.get("STUDY_ROM_CONFIG"), "set STUDY_ROM_CONFIG to the model's config (the planning frame)"
    in_force = protocols.roms_of(in_force_cfg)
    base = Builder()
    base.add("zero", {}, kind="repeat", ref="open", side="start", visit=0)
    zero = protocols.to_ranges(base.out, {j: list(map(float, ROM[j])) for j in JOINTS}, in_force, "model")
    poses, skipped = check_block(in_force)
    poses = poses + repeat_poses(poses)
    blocks = [("N00-baseline", zero, [], None), ("C01-check", poses, skipped, "pending")]
    night = {"tag": tag, "hand": hand, "check_of": of, "runs": {"A": run, "B": run}, "angles": SPARSE_ANGLES,
             "bench": str(bench), "motors": motors, "track_ma": track_ma, "rom_config": str(in_force_cfg),
             "reference_config": os.environ["STUDY_ROM_CONFIG"],
             "steps": [{"name": "preflight", "kind": "preflight", "minutes": 1},
                       {"name": "snapshot", "kind": "snapshot", "run": run, "minutes": 1}], "sessions": []}
    for name, configs, skip, mount in blocks:
        sdir = STUDY / "sessions" / f"{tag}-{name}"
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "plan.json").write_text(json.dumps(
            {"calibration": run, "part": name.split("-", 1)[1], "pilot": False, "angles": SPARSE_ANGLES,
             "mount": mount, "joints": JOINTS, "configs": configs, "skipped": skip, "night": tag, "block": name,
             "closed_loop": False}, indent=1))
        night["steps"].append({"name": name, "kind": "collect", "run": run, "session": str(sdir), "poses": len(configs),
                               "minutes": protocols.minutes(len(configs), len(SPARSE_ANGLES))})
        night["sessions"].append(str(sdir))
        if name == "N00-baseline":
            night["steps"].append({"name": "mount", "kind": "mount", "run": run, "from": str(sdir), "minutes": 1})
    night["steps"].append({"name": "check", "kind": "check", "run": run, "minutes": 1, "of": of,
                           "from": str(STUDY / "sessions" / f"{tag}-C01-check")})
    (STUDY / "night").mkdir(parents=True, exist_ok=True)
    (STUDY / "night" / f"{tag}.json").write_text(json.dumps(night, indent=1))
    return night


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("--run", required=True)
    p.add_argument("--bench", type=Path, required=True)
    p.add_argument("--hand", required=True, help="the hand's id (orca_core's hand store)")
    p.add_argument("--of", required=True, help="the measurement run checked (its folder)")
    p.add_argument("--in-force", type=Path, required=True, help="the run's config: the ranges in force")
    p.add_argument("--motors", default="feetech")
    p.add_argument("--track-ma", type=float, default=500.0)
    a = p.parse_args()
    n = main(a.tag, a.run, a.bench.expanduser(), a.motors, a.track_ma, a.hand, a.of, a.in_force.expanduser())
    for s in n["steps"]:
        print(f"{s['name']:14s} {s.get('poses', ''):>4} poses {s['minutes']:4d} min")
