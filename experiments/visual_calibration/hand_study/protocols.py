"""The hand run's protocols (run_hand --protocol): the training block's pose design, the fixed
held-out set every run scores on, the check's poses, and the frame they are planned in.

Planned on a fixed reference: a run plans its poses in joint angles over the model's ranges (its
reference config, STUDY_ROM_CONFIG while the plans are built) and commands each joint at the same
share of its range under the ranges in force (`to_ranges`). orca_core maps a range's ends to the
motor limits of the hand's calibration, so the same share is the same motor target whatever ranges
are in force: two runs of a hand move its motors to the same places and can be compared (planned
over the ranges in force, the same commanded angle went to targets up to 7° apart after a write).

The held-out set (heldout_v1.json) is fixed: the 26 poses of run 20261127-005519's block N08-V with
the ranges they were commanded under; every run commands them through `to_ranges` too. The check
after a write takes its 12 poses `check` from it.

A training design is a `Design`: each joint swept at `sweep` (shares of its range: 0 its low end, 1
its high end), `random` random poses, the open hand first, every pose approached from below. A new
design (a grid with random poses for coupled maps) is one more entry in DESIGNS with its own `build`.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

HELDOUT_FILE = Path(__file__).with_name("heldout_v1.json")
HELDOUT_BLOCK = "N08-V"       # the measurement's held-out block (night_quick)
TRAINING_BLOCK = "N07-short"
DEFAULT = "short"             # the console's protocol; "full" on the command line


@dataclass(frozen=True)
class Design:
    """A training block's poses (see the module): built over configs.ROM, the planning frame."""
    name: str
    sweep: tuple[float, ...]
    random: int = 6
    seed: int = 33
    tag: str = "short"

    def point_id(self, j: str, share: float) -> str:
        """`short-<joint>-NN`: NN the point's place on a thirds grid (00 low end, 02 two thirds, 03 high
        end: the ids the 4-point block had), else its share in hundredths."""
        k = share * 3
        return f"{self.tag}-{j}-{round(k):02d}" if abs(k - round(k)) < 1e-9 else f"{self.tag}-{j}-s{round(share * 100):03d}"

    def build(self):
        from hand_study.configs import JOINTS, ROM
        from hand_study.night_plan import approach
        from hand_study.plan import Builder
        b = Builder()
        b.add("open-0", {}, kind="repeat", ref="open", side="start", visit=0)
        for j in JOINTS:
            lo, hi = ROM[j]
            for share in self.sweep:
                v = float(lo if share == 0 else hi if share == 1 else round(lo + share * (hi - lo), 1))   # the ends exact
                cid = self.point_id(j, share)
                q = b.free_with_neighbour(j, v, {})
                if q is None:
                    b.skipped.append({"id": cid, "q": {j: v}, "pair": "no free neighbour", "gap": None})
                    continue
                b.add(cid, q, kind="sweep", joint=j, dir="up", value=v, share=round(share, 4))
        if self.random:
            b.random(self.random, JOINTS, seed=self.seed, tag=f"{self.tag}-random")
        approach(b)
        return b


# the short protocol (27 Nov, lean-3pt): each joint at its low end, two thirds and high end, 6 random
DESIGNS = {"short": Design("short", (0.0, 2 / 3, 1.0)),
           "full": Design("full", (0.0, 1 / 3, 2 / 3, 1.0))}       # the 4-point block before it


def design(protocol: str) -> Design:
    if protocol not in DESIGNS:
        raise SystemExit(f"no protocol {protocol!r}: one of {', '.join(DESIGNS)}")
    return DESIGNS[protocol]


# ---- the frame: shares of each joint's range

def convert(q: dict[str, float], src: dict, dst: dict) -> dict[str, float]:
    """Joint angles under ranges `src` as the angles at the same share of each range under `dst`
    (joints `dst` lacks, or with an empty range, kept as they are)."""
    out = {}
    for j, v in q.items():
        if j in src and j in dst and float(src[j][1]) != float(src[j][0]):
            (a, b), (c, d) = map(float, src[j]), map(float, dst[j])
            out[j] = round(c + (float(v) - a) / (b - a) * (d - c), 3)
        else:
            out[j] = v
    return out


def to_ranges(configs: list[dict], src: dict, dst: dict, ref: str) -> list[dict]:
    """The poses `configs` (planned under `src`) commanded under the ranges in force `dst`: q and
    the approach poses converted, the planned ones kept as q_ref / via_ref, `ref` naming the frame."""
    out = []
    for c in configs:
        c = dict(c)
        c["q_ref"], c["q"], c["ref"] = c["q"], convert(c["q"], src, dst), ref
        if c.get("via"):
            c["via_ref"], c["via"] = c["via"], [convert(v, src, dst) for v in c["via"]]
        out.append(c)
    return out


def collision_free(b, configs: list[dict]) -> tuple[list[dict], list[dict]]:
    """The converted poses whose parts do not touch on the model in the degrees they are commanded at
    (nor their approach poses), and the rest, skipped with why. Touch, not the planner's margin: the
    poses kept that margin where they were planned, and the held-out set must stay the same set (on
    the model's ranges two of its poses come 0.1-0.3 mm inside the margin, with 1.5 mm and more left)."""
    kept, skipped = [], []
    for c in configs:
        for q in (c["q"], *(c.get("via") or [])):
            gap, pair = b.c.clearance(q)
            if gap + b.c.margin.get(pair, 0.0) < 0:
                skipped.append({"id": c["id"], "q": c["q"], "pair": pair, "gap": round(gap, 1),
                                "why": "its parts touch on the model under the ranges in force"})
                break
        else:
            kept.append(c)
    return kept, skipped


def roms_of(config: Path | str) -> dict[str, list[float]]:
    import yaml
    return {j: [float(x) for x in r] for j, r in yaml.safe_load(Path(config).read_text())["joint_roms"].items()}


# ---- the held-out set

def heldout_doc() -> dict:
    return json.loads(HELDOUT_FILE.read_text())


def heldout(dst: dict, ids: list[str] | None = None) -> list[dict]:
    """The held-out poses (`ids`: these, in the file's order) commanded under the ranges in force `dst`."""
    doc = heldout_doc()
    configs = [c for c in doc["configs"] if ids is None or c["id"] in ids]
    return to_ranges(configs, doc["rom"], dst, f"heldout_v{doc['version']}")


def check_ids() -> list[str]:
    return list(heldout_doc()["check"])


# ---- how long a block takes

def pose_seconds(n_stops: int) -> float:
    """A pose of a hand run at the plate's 30°/s and the hand's 45°/s: measured on ser-2161 (27 Nov)
    17.3-17.8 s with 4 stops and 21.1-23.3 s with 5 (N07 / N08-V)."""
    return 2.0 + 4.0 * n_stops


def minutes(poses: int, n_stops: int) -> int:
    return max(1, round(poses * pose_seconds(n_stops) / 60))
