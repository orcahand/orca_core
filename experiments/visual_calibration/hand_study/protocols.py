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
from dataclasses import dataclass, replace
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
    open: bool = True           # the open hand first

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
        if self.open:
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


# ---- the hybrid block (pose-opt hybrid.py / hybrid_stops.py, 30 Nov): a training block of its own
# before N07-short in the same run, so a map trained on it and one trained on N07 score on the same
# held-out set. 13 poses: the open hand; 5 poses covering all 32 non-wrist stops (each joint at its
# low and its high end once, several joints at a stop per pose, at most 2 fingers with a flexed
# (high) mcp or pip, every other joint at 0); 5 poses with each joint at two thirds of its range
# (one finger at a time; the thumb's flexion with the pinky, its base with the wrist); the wrist at
# each end, everything else at 0, except that the wrist goes fully back only with the fingers curled
# WRIST_CURL_DEG per joint (it jammed with the fingers out), reached by curling them first
# at wrist 0. Every pose is checked with the planner's margins on the printed parts (Builder.add).

HYBRID_BLOCK = "N06-hybrid"
HYBRID_SHARE = 2 / 3
WRIST_CURL_DEG = 30.0
FOUR = ("index", "middle", "ring", "pinky")
_L, _H = 0, 1
# the stop cover (pose-opt hybrid.py's greedy, at most 2 flexed fingers, on the v2 models' reference
# ranges: every run's planning frame): per pose {joint: 0 its low end, 1 its high end}
HYBRID_STOPS = (
    {"thumb_mcp": _H, "index_pip": _H, "middle_pip": _H, "thumb_cmc": _L, "thumb_abd": _L, "thumb_dip": _L,
     "index_abd": _H, "index_mcp": _L, "middle_abd": _H, "middle_mcp": _L, "ring_abd": _H, "ring_mcp": _L,
     "ring_pip": _L, "pinky_abd": _L, "pinky_mcp": _L, "pinky_pip": _L},
    {"thumb_dip": _H, "middle_mcp": _H, "ring_pip": _H, "thumb_abd": _H, "thumb_mcp": _L, "index_pip": _L,
     "middle_pip": _L, "index_abd": _L, "middle_abd": _L, "ring_abd": _L, "pinky_abd": _L},
    {"index_mcp": _H, "ring_mcp": _H, "index_abd": _H, "middle_abd": _H, "ring_abd": _H, "pinky_abd": _H},
    {"pinky_mcp": _H, "thumb_cmc": _H},
    {"pinky_pip": _H},
)
# the two-thirds poses: these joints at two thirds of their ranges together, the rest at 0 (the whole
# thumb at two thirds curls its tip into the palm: its flexion goes with the pinky's pose)
HYBRID_MIDS = {"index": ("index_abd", "index_mcp", "index_pip"), "middle": ("middle_abd", "middle_mcp", "middle_pip"),
               "ring": ("ring_abd", "ring_mcp", "ring_pip"),
               "pinky-thumb": ("pinky_abd", "pinky_mcp", "pinky_pip", "thumb_mcp", "thumb_dip"),
               "thumb-wrist": ("thumb_cmc", "thumb_abd", "wrist")}


@dataclass(frozen=True)
class Hybrid:
    """The hybrid block's poses (see above), built over configs.ROM, the planning frame."""
    name: str = "hybrid"
    tag: str = "hyb"

    def build(self):
        from hand_study.configs import REST, ROM
        from hand_study.night_plan import approach
        from hand_study.plan import ABDS, Builder
        b = Builder()

        def end(j, s):
            return float(ROM[j][s])

        def mid(j):
            return float(round(ROM[j][0] + HYBRID_SHARE * (ROM[j][1] - ROM[j][0]), 1))
        b.add(f"{self.tag}-open", {}, kind="open")
        for k, stops in enumerate(HYBRID_STOPS):
            b.add(f"{self.tag}-stops-{k + 1}", {j: end(j, s) for j, s in stops.items()}, kind="stops",
                  stops={j: "hi" if s else "lo" for j, s in stops.items()})
        for name, joints in HYBRID_MIDS.items():
            q = {j: mid(j) for j in joints}
            abd = next((j for j in joints if j in ABDS), None)
            if abd and not b.c.free(q):                 # its abduction alone collides: the others fan with it
                q = b.free_with_neighbour(abd, q[abd], {j: v for j, v in q.items() if j != abd}) or q
            b.add(f"{self.tag}-mid-{name}", q, kind="mid", joints=list(joints), share=round(HYBRID_SHARE, 4))
        b.add(f"{self.tag}-wrist-hi", {"wrist": end("wrist", 1)}, kind="wrist", stops={"wrist": "hi"})
        curled = {f"{f}_{k}": WRIST_CURL_DEG for f in FOUR for k in ("mcp", "pip")}
        thumb = {"thumb_mcp": WRIST_CURL_DEG, "thumb_dip": WRIST_CURL_DEG}
        if b.c.free({**curled, **thumb, "wrist": end("wrist", 0)}):
            curled = {**curled, **thumb}
        if b.add(f"{self.tag}-wrist-lo", {**curled, "wrist": end("wrist", 0)}, kind="wrist", stops={"wrist": "lo"},
                 curled=WRIST_CURL_DEG):
            b.out[-1]["via"] = [{**REST, **curled}]         # curled first at wrist 0, then the wrist goes back
            b.out[-1]["approach"] = "curled at wrist 0, the wrist from above"
        approach(b)
        return b


HYBRID = Hybrid()

# ---- the short hybrid protocol (1 Dec): the hybrid block, then a training block of N07-short's 6
# random poses alone (its Design without the open hand and the sweep: the same generator, seed and
# ids, and Builder.random draws them whatever came before, so they are N07-short's own poses), then
# the held-out set. Offline on hand-C's runs 3 and 2 (held-out RMS of the coupled map): the hybrid
# block alone 2.23 / 2.71°, with the 6 random poses 2.02 / 2.49°, the full N07 (58 poses) 1.98 /
# 2.39°: the random poses pin the run's coupling, with 52 poses fewer than N07-short.
RANDOM_BLOCK = "N07-random"
RANDOM = replace(DESIGNS["short"], name="random", sweep=(), open=False)

# protocols with a block of their own before the training block
EXTRA_BLOCKS = {"hybrid": (HYBRID_BLOCK, HYBRID), "hybrid-short": (HYBRID_BLOCK, HYBRID)}
# protocols whose training block is not N07-short (DESIGNS'), with its design
TRAINING = {"hybrid-short": (RANDOM_BLOCK, RANDOM)}
PROTOCOLS = sorted({*DESIGNS, *EXTRA_BLOCKS})
PROTOCOL_ENV = "STUDY_PROTOCOL"     # run_hand's default --protocol (the console passes none)
# the blocks a fit of the ranges trains on, by name
COMPARE_FITS = {"N07": (TRAINING_BLOCK,), "hybrid": (HYBRID_BLOCK,), "hybrid+N07": (HYBRID_BLOCK, TRAINING_BLOCK),
                "hybrid+random": (HYBRID_BLOCK, RANDOM_BLOCK)}
# a protocol with a block of its own: the fits its `compare` step makes, each scored on the held-out set
# (the first: the reference of the paired differences), and the one its ranges (the `ranges` step,
# what is written) come from unless STUDY_RANGES_FROM names another of them
COMPARES = {"hybrid": ("N07", "hybrid", "hybrid+N07"), "hybrid-short": ("hybrid", "hybrid+random")}
RANGES_DEFAULT = {"hybrid": "N07", "hybrid-short": "hybrid+random"}
RANGES_ENV = "STUDY_RANGES_FROM"


def design(protocol: str) -> Design:
    """A protocol's training design (one with a block of its own before it: the short one, or its
    own in TRAINING)."""
    if protocol in TRAINING:
        return TRAINING[protocol][1]
    if protocol in EXTRA_BLOCKS:
        return DESIGNS["short"]
    if protocol not in DESIGNS:
        raise SystemExit(f"no protocol {protocol!r}: one of {', '.join(PROTOCOLS)}")
    return DESIGNS[protocol]


def training_block(protocol: str) -> tuple[str, Design]:
    """(name, design) of a protocol's training block: N07-short unless TRAINING names another."""
    return TRAINING.get(protocol) or (TRAINING_BLOCK, design(protocol))


def extra_block(protocol: str) -> tuple[str, Hybrid] | None:
    """(name, design) of the block a protocol takes before its training block; None: none."""
    return EXTRA_BLOCKS.get(protocol)


def compare_fits(protocol: str) -> dict[str, tuple[str, ...]]:
    """The fits a protocol's `compare` step makes (name -> its blocks); {}: it has none."""
    return {k: COMPARE_FITS[k] for k in COMPARES.get(protocol, ())}


def ranges_from(protocol: str, env: dict | None = None) -> str:
    """The COMPARE_FITS entry a run's ranges are fitted on: N07 (production) for a protocol without a
    block of its own; else its RANGES_DEFAULT unless STUDY_RANGES_FROM names another of its fits."""
    import os
    if protocol not in EXTRA_BLOCKS:
        return "N07"
    want = ((os.environ if env is None else env).get(RANGES_ENV) or RANGES_DEFAULT[protocol]).strip()
    if want not in COMPARES[protocol]:
        raise SystemExit(f"{RANGES_ENV}={want!r}: one of {', '.join(COMPARES[protocol])}")
    return want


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


REPEAT_TAG = "-again"   # a check pose taken a second time, along its first take's approach (night_check.repeat_poses)


def is_repeat(pose_id: str) -> bool:
    return pose_id.endswith(REPEAT_TAG)


# ---- how long a block takes

def pose_seconds(n_stops: int) -> float:
    """A pose of a hand run at the plate's 30°/s and the hand's 45°/s: on the Pi rig 16.3-16.7 s with
    5 stops (ser-5962, 9 Dec: N06-hybrid 13 in 212 s, N07-random 6 in 100 s, N08-V 26 in 424 s); the
    laptop rig took 21.1-23.3 s (hand-A, 27 Nov)."""
    return 1.5 + 3.0 * n_stops


def minutes(poses: int, n_stops: int) -> int:
    return max(1, round(poses * pose_seconds(n_stops) / 60))
