"""One hand's quick visual recalibration evaluated on its validation block: the maps fitted on the
short block (hard stops refitted, LUT) against the configs given (--rom NAME=config.yaml, each a
ROM for orca_core's linear map under the same calibration run). Run once per hand, each in its
own process (STUDY_ROM_CONFIG sets the LUT's knots), then compare the JSON files.

    python -m hand_study.quick --short S --val V --run RUN --rom packaged=... [--drop ID] --out OUT.json
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from hand_study import analysis, hardstops, protocols, scoring
from hand_study.configs import JOINTS
from hand_study.lut import fit_rows


def roms(path: Path) -> dict:
    return {j: list(map(float, r)) for j, r in yaml.safe_load(path.read_text())["joint_roms"].items()}


def vision(R: list[dict]) -> dict:
    split = {j: [r["split"][j] for r in R if r["split"].get(j) is not None] for j in JOINTS}
    return {"rms_px_median": round(float(np.median([r["rms_px"] for r in R])), 2),
            "split_median": {j: round(float(np.median(v)), 2) for j, v in split.items() if v},
            "seen_share": {j: round(float(np.mean(np.array(v) <= hardstops.SPLIT_MAX_DEG)), 2) for j, v in split.items() if v}}


def repeat(R: list[dict], a: str, b: str) -> dict | None:
    """The same pose at the start and the end of the block: measured difference per joint."""
    ra, rb = next((r for r in R if r["id"] == a), None), next((r for r in R if r["id"] == b), None)
    if not ra or not rb:
        return None
    d = {j: round(rb["measured"][j] - ra["measured"][j], 2) for j in JOINTS}
    return {"per_joint": d, "rms": round(float(np.sqrt(np.mean(np.square(list(d.values()))))), 2)}


def check(val: Path, run: str, stops: dict[str, dict], recorded: list[str] | None = None) -> dict:
    """The hand's accuracy on its held-out block (true minus predicted, deg) with orca_core's linear map
    under calibration `run`: the ranges in force before (the archived ones: the board's) and the fitted
    `stops` (hardstops.fit) of the joints `recorded` in joint_ranges.yaml (default: every joint the fit
    identified), the old range for the rest; which of them are written (scoring.choose: the fit, unless
    clearly worse than the board's, overall and per joint), the report of each (scoring.summary:
    `report` before / fit / chosen) and the verdict on the ranges written (scoring.verdict: ok, warn,
    fail; `why`), with the joints above their own warn level (`joint_warn`, scoring.joint_warnings: a
    warning, the verdict unchanged). `after`: the ranges written (the fit's, with the board's for the
    joints in `kept`); `check_poses`: their errors on the check poses (protocols.check_ids), each
    check's paired reference (in_force)."""
    V_all = analysis.rows([val])
    V = hardstops.good(V_all)
    planned = len((json.loads((val / "plan.json").read_text()) if (val / "plan.json").exists() else {}).get("configs")
                  or []) or len(V_all)
    rec = set(recorded if recorded is not None else (j for j, s in stops.items() if s["identifiable"]))
    changed = sorted(j for j in rec if j in stops and list(stops[j]["new"]) != list(stops[j]["old"]))
    before = hardstops.Linear(run)
    fit = hardstops.Linear(run, {j: stops[j]["new"] if j in rec else stops[j]["old"] for j in JOINTS})
    c = scoring.choose(V, before, fit, changed)
    after = hardstops.Linear(run, {j: stops[j]["new"] if j in rec and j not in c["keep"] else stops[j]["old"]
                                   for j in JOINTS})
    report = {k: scoring.summary(c[f"E_{k}"], c["idx"]) for k in ("board", "fit", "chosen")}
    state, why = scoring.verdict(report["chosen"], planned)
    E_after = scoring.errors(V, lambda r, j: after.joint(j, r["motor"][j]))
    return {"run": run, "val": val.name, "n": len(V), "n_all": len(V_all), "planned": planned, "recorded": sorted(rec),
            "before": hardstops.accuracy(V, lambda r, j: before.joint(j, r["motor"][j])),
            "after": hardstops.accuracy(V, lambda r, j: after.joint(j, r["motor"][j])),
            "report": report, "worse_overall": c["worse_overall"], "worse": c["worse"], "effect": c["effect"],
            "kept": c["keep"], "joint_warn": scoring.joint_warnings(report["chosen"]),
            "check_poses": scoring.pose_errors(V, E_after, protocols.check_ids()),
            "verdict": state, "why": why, "excluded": list(analysis.EXCLUDED),
            "rules": {"clearly_worse": scoring.CLEARLY_WORSE, "min_effect": scoring.MIN_EFFECT_DEG, "boot": scoring.BOOT, "min_poses": scoring.MIN_HELDOUT_POSES,
                      "warn_rms": scoring.WARN_RMS_DEG, "fail_rms": scoring.FAIL_RMS_DEG,
                      "joint_warn": scoring.JOINT_WARN_DEG}}


def in_force(val: Path, run: str, min_solved: int, measured: dict | None = None) -> dict:
    """The hand's accuracy on the check block `val` (true minus predicted, deg) with the ranges in
    force when calibration `run` was archived: after a measurement, the ones it recorded (and wrote
    to the board). `n` of the `poses` taken were solved well (`n_all` solved at all, as quick.check
    counts), `unsolved` the block's poses that were not (its plan's, taken or not). `joints`: each
    joint's RMS here against the measurement's own RMS on the same poses with the ranges it wrote
    (its `check_poses`, paired: scoring.check_joints) plus its margin, `failed` those over their
    limit, `not_measured` those the check could not tell (reported, not failed). `ok`: at least
    `min_solved` were solved well and no joint failed. `measured`: the measurement's quick.check,
    whose `after` accuracy is shown beside; `differs`: the joints it recorded whose range in force
    here is not the one it measured (the hand was not reconnected, or its file changed since)."""
    V_all = analysis.rows([val])
    V = hardstops.good(V_all)
    now = hardstops.Linear(run)
    taken = sorted(p.parent.name for p in val.glob("configs/*/meta.json"))
    planned = [c["id"] for c in (json.loads((val / "plan.json").read_text()) if (val / "plan.json").exists()
                                 else {}).get("configs") or []] or taken
    unsolved = [p for p in planned if p not in {r["id"] for r in V}]
    joints = scoring.check_joints(scoring.errors(V, lambda r, j: now.joint(j, r["motor"][j])),
                                  scoring.errors_of(V, (measured or {}).get("check_poses") or {}))
    failed = [j for j, d in joints.items() if d["state"] == "fail"]
    out = {"run": run, "val": val.name, "n": len(V), "n_all": len(V_all), "min_solved": min_solved,
           "poses": len(taken), "unsolved": unsolved, "joints": joints, "failed": failed,
           "not_measured": [j for j, d in joints.items() if d["state"] == "not measured"],
           "ok": len(V) >= min_solved and not failed,
           "accuracy": hardstops.accuracy(V, lambda r, j: now.joint(j, r["motor"][j])),
           "measured_after": (measured or {}).get("after"), "differs": []}
    if measured:
        stops = measured.get("stops") or {}
        out["differs"] = sorted(j for j in measured.get("recorded") or [] if j in stops and j in now.rom
                                and not np.allclose(now.rom[j], stops[j]["new"], atol=0.05))
    return out


def main(short: Path, val: Path, run: str, extra_roms: dict[str, Path], drop: list[str]) -> dict:
    S_all = analysis.rows([short])
    s_ex = list(analysis.EXCLUDED)
    V_all = [r for r in analysis.rows([val]) if r["id"] not in drop]
    v_ex = list(analysis.EXCLUDED)
    S, V = hardstops.good(S_all), hardstops.good(V_all)
    stops = hardstops.fit(S, run)
    lut = fit_rows(S)
    P = {}
    for name, p in extra_roms.items():
        L = hardstops.Linear(run, roms(p))
        P[name] = lambda r, j, L=L: L.joint(j, r["motor"][j])
    L0 = hardstops.Linear(run)
    P["calibrated_config"] = lambda r, j: L0.joint(j, r["motor"][j])
    Ls = hardstops.Linear(run, {j: stops[j]["new"] for j in JOINTS})
    P["refit_short"] = lambda r, j: Ls.joint(j, r["motor"][j])
    cache: dict = {}

    def lut_p(r, j):
        if r["id"] not in cache:
            cache[r["id"]] = lut.forward(r["commanded"])
        return cache[r["id"]][j]
    P["lut_short"] = lut_p
    return {"run": run, "short": short.name, "val": val.name, "drop": drop,
            "n": {"short": len(S), "short_all": len(S_all), "val": len(V), "val_all": len(V_all)},
            "excluded": {"short": s_ex, "val": v_ex},
            "blunders": [r["id"] for r in S_all + V_all if r["rms_px"] > hardstops.RMS_MAX_PX],
            "val": {k: hardstops.accuracy(V, f) for k, f in P.items()},
            "train": {k: hardstops.accuracy(S, f) for k, f in P.items()},
            "stops": stops, "vision": {"short": vision(S), "val": vision(V)},
            "repeat_open": repeat(V_all, "v-open-a", "v-open-b"),
            "val_ids": [r["id"] for r in V]}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--short", type=Path, required=True)
    p.add_argument("--val", type=Path, required=True)
    p.add_argument("--run", required=True)
    p.add_argument("--rom", action="append", default=[], help="NAME=config.yaml")
    p.add_argument("--drop", action="append", default=[])
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--est", default="est.json")
    a = p.parse_args()
    analysis.EST = a.est
    res = main(a.short, a.val, a.run, {k: Path(v).expanduser() for k, v in (x.split("=", 1) for x in a.rom)}, a.drop)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=1, default=float))
    for k, v in res["val"].items():
        print(f"{k:18s} {v['all']}")
