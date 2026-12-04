"""A hybrid run's comparison of training blocks (night_quick's `compare` step): the hard stops
fitted on each block (hardstops.fit: N07-short, the hybrid block, both together; in a hybrid-short
run the hybrid block, and it with N07-short's random poses) scored on the same held-out block as
the run's own accuracy step scores its fit (quick.check: the board's ranges, the fit alone, the
ranges it would write), and each against the first (N07; hybrid-short: hybrid) on the same cells and
resamples (paired: RMS difference and its 95 % range, the share of resamples it is better in).
Written to proposed/compare.json; nothing is staged and nothing goes onto the hand.

    STUDY_RUN=<run> python -m hand_study.compare --run qRUN --val <run>/sessions/TAG-N08-V \\
        N07=<run>/sessions/TAG-N07-short hybrid=<run>/sessions/TAG-N06-hybrid
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from hand_study import analysis, hardstops, paths, quick, scoring
from hand_study.configs import JOINTS

OUT_FILE = "compare.json"


def main(fits: dict[str, list[str]], val: Path, run: str, production: str | None = None) -> dict:
    """`fits`: name -> its training sessions (the first: the reference of the paired differences)."""
    V = hardstops.good(analysis.rows([val]))
    idx = scoring.resamples(len(V))
    out = {"run": run, "val": val.name, "n": len(V), "production": production, "fits": {}}
    errs = {}
    for name, sessions in fits.items():
        R = analysis.rows([Path(s) for s in sessions])
        excluded = len(analysis.EXCLUDED)          # (quick.check reads the held-out rows next)
        stops = hardstops.fit(R, run)
        acc = quick.check(val, run, stops)
        rec = {j for j, s in stops.items() if s["identifiable"]}
        lin = hardstops.Linear(run, {j: stops[j]["new"] if j in rec else stops[j]["old"] for j in JOINTS})
        errs[name] = scoring.errors(V, lambda r, j, lin=lin: lin.joint(j, r["motor"][j]))
        out["fits"][name] = {"sessions": [Path(s).name for s in sessions], "n_train": len(R),
                             "excluded_train": excluded,
                             "stops": {j: {k: s[k] for k in ("old", "new", "n", "dropped", "t_span", "identifiable", "rms")}
                                       for j, s in stops.items()},
                             "report": acc["report"], "kept": acc["kept"], "verdict": acc["verdict"], "why": acc["why"],
                             "joint_warn": acc["joint_warn"]}
    ref = next(iter(errs), None)
    for name, E in errs.items():
        if name == ref:
            continue
        out["fits"][name]["vs_" + ref] = paired(errs[ref], E, idx)
    paths.write_json(hardstops.OUT / OUT_FILE, out)
    return out


def paired(Ea: np.ndarray, Eb: np.ndarray, idx: np.ndarray) -> dict:
    """b against a on the cells both have, per resample: RMS(b) - RMS(a) (< 0: b better), its 95 %
    range and the share of resamples b is better in; per joint the plain RMS difference."""
    both = ~np.isnan(Ea) & ~np.isnan(Eb)
    A, B = np.where(both, Ea, np.nan), np.where(both, Eb, np.nan)
    if not both.any():
        return {"values": 0, "d": None, "range95": None, "better": None, "joints": {}}
    ta, _ = scoring._boot_rms(A, idx)
    tb, _ = scoring._boot_rms(B, idx)
    d = tb - ta
    def rms(E):
        return float(np.sqrt(np.nanmean(E ** 2)))
    joints = {}
    for k, j in enumerate(JOINTS):
        if both[:, k].any():
            joints[j] = round(rms(B[:, k]) - rms(A[:, k]), 2)
    return {"values": int(both.sum()), "d": round(rms(B) - rms(A), 3),
            "range95": [round(float(x), 3) for x in np.nanpercentile(d, [2.5, 97.5])],
            "better": round(float(np.nanmean(d < 0)), 3), "joints": joints}


def line(res: dict) -> str:
    """One line: per fit its held-out RMS (the fit alone) and its paired difference to the first."""
    parts = []
    for name, f in res["fits"].items():
        r = f["report"]["fit"].get("rms")
        s = f"{name} {r if r is not None else '-'}"
        vs = next((v for k, v in f.items() if k.startswith("vs_")), None)
        if vs and vs.get("d") is not None:
            s += f" ({vs['d']:+.2f}, 95 % {vs['range95'][0]:+.2f}..{vs['range95'][1]:+.2f}, better in {100 * vs['better']:.0f} %)"
        parts.append(s)
    return (f"held-out RMS by training block (fit alone, deg, {res['n']} poses): " + "; ".join(parts)
            + (f"; ranges written from {res['production']}" if res.get("production") else ""))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("fits", nargs="+", help="NAME=SESSION[,SESSION...] (the first: the reference)")
    p.add_argument("--val", type=Path, required=True)
    p.add_argument("--run", required=True)
    a = p.parse_args()
    res = main({k: v.split(",") for k, v in (f.split("=", 1) for f in a.fits)}, a.val, a.run)
    print(line(res))
