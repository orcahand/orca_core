"""One hand's quick visual recalibration evaluated on its validation block: the maps fitted on the
short block (hard stops refitted, LUT) against the configs given (--rom NAME=config.yaml, each a
ROM for orca_core's linear map under the same calibration run). Run once per hand, each in its
own process (STUDY_ROM_CONFIG sets the LUT's knots), then compare the JSON files.

    python -m hand_study.quick --short S --val V --run RUN --rom packaged=... [--drop ID] --out OUT.json
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml

from hand_study import analysis, hardstops, paths, protocols, scoring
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


def check(val: Path, run: str, stops: dict[str, dict], recorded: list[str] | None = None,
          joint_map: dict | None = None) -> dict:
    """The hand's accuracy on its held-out block (true minus predicted, deg) with orca_core's linear map
    under calibration `run`: the ranges in force before (the archived ones: the board's) and the fitted
    `stops` (hardstops.fit) of the joints `recorded` in joint_ranges.yaml (default: every joint the fit
    identified), the old range for the rest; which of them are written (scoring.choose: the fit, unless
    clearly worse than the board's, overall and per joint), the report of each (scoring.summary:
    `report` before / fit / chosen) and the verdict on the ranges written (scoring.verdict: ok, warn,
    fail; `why`), with the joints above their own warn level (`joint_warn`, scoring.joint_warnings: a
    warning, the verdict unchanged). `after`: the ranges written (the fit's, with the board's for the
    joints in `kept`); `check_poses`: their errors on the check poses (protocols.check_ids), each
    check's paired reference (in_force). With `joint_map` (joint_map_fit.fit's document, staged
    beside the ranges) the fit and the ranges written are the map's. With straight lines in force a
    joint clearly worse than its board line keeps that line (its row in the map). With a map in force
    the new map is judged whole, on every joint (scoring.choose per_joint=False): clearly worse
    overall, the map in force stays, whole, with the board's ranges (`joint_map`: the map written,
    None when every joint kept the board's straight lines). `after_lines` / `report_lines`: the same ranges written as straight lines, scored
    on the same poses (None without a map written)."""
    from hand_study import joint_map_fit
    V_all = analysis.rows([val])
    V = hardstops.good(V_all)
    planned = len((json.loads((val / "plan.json").read_text()) if (val / "plan.json").exists() else {}).get("configs")
                  or []) or len(V_all)
    rec = set(recorded if recorded is not None else (j for j, s in stops.items() if s["identifiable"]))
    changed = sorted(j for j in rec if j in stops and list(stops[j]["new"]) != list(stops[j]["old"]))
    before = hardstops.Linear(run)
    L_run = getattr(before, "L", None)
    if getattr(L_run, "joint_map", None) is not None:
        # The board's (the hand's in force) read through the joint map measured earlier.
        before = joint_map_fit.MapModel(run, L_run.joint_map.doc)
    fit = hardstops.Linear(run, {j: stops[j]["new"] if j in rec else stops[j]["old"] for j in JOINTS})
    written = None
    if joint_map:
        # The map changes every joint it fits, whether or not its straight line moved.
        fit = joint_map_fit.MapModel(run, joint_map_fit.with_board_rows(joint_map, L_run, set(JOINTS) - rec)
                                     or joint_map)
        changed = sorted(j for j in rec if j in stops)
    board_map = getattr(L_run, "joint_map", None)
    whole = bool(joint_map) and board_map is not None
    if whole:
        # A new map replacing the map in force is kept or replaced whole: a joint kept on its own would
        # be judged against the map in force but written as the board range's straight line. Every
        # joint is judged, the unrecorded ones too: they are written as the board's straight lines.
        c = scoring.choose(V, before, fit, sorted(set(JOINTS)), per_joint=False)
        c["keep"] = {j: why for j, why in c["keep"].items() if j in rec}
    else:
        # Straight lines in force: a joint judged against the board's line is written as that line.
        c = scoring.choose(V, before, fit, changed)
    after = hardstops.Linear(run, {j: stops[j]["new"] if j in rec and j not in c["keep"] else stops[j]["old"]
                                   for j in JOINTS})
    lines = None
    if joint_map:
        if whole and c["keep"]:
            # Clearly worse overall than the map in force: that map stays, whole, with its ranges.
            written = board_map.doc
        else:
            written = joint_map_fit.with_board_rows(joint_map, L_run, set(c["keep"]) | (set(JOINTS) - rec))
        if written is not None:
            lines = after                          # the same ranges as straight lines, scored beside
            after = joint_map_fit.MapModel(run, written)
    on_after = scoring.predictor(after)
    on_before = scoring.predictor(before)
    report = {k: scoring.summary(c[f"E_{k}"], c["idx"]) for k in ("board", "fit", "chosen")}
    E_after = scoring.errors(V, on_after)
    if joint_map or getattr(L_run, "joint_map", None) is not None:
        # What is written is scored: the new map, the map in force carried whole, or straight lines
        # (a kept joint's is the board range's; a run that writes no map leaves the hand on lines).
        report["chosen"] = scoring.summary(E_after, c["idx"])
    state, why = scoring.verdict(report["chosen"], planned)
    on_lines = scoring.predictor(lines) if lines is not None else None
    return {"run": run, "val": val.name, "n": len(V), "n_all": len(V_all), "planned": planned, "recorded": sorted(rec),
            "before": hardstops.accuracy(V, on_before),
            "after": hardstops.accuracy(V, on_after), "joint_map": written,
            "after_lines": hardstops.accuracy(V, on_lines) if on_lines is not None else None,
            "report_lines": scoring.summary(scoring.errors(V, on_lines), c["idx"]) if on_lines is not None else None,
            "report": report, "worse_overall": c["worse_overall"], "worse": c["worse"], "effect": c["effect"],
            "kept": c["keep"], "joint_warn": scoring.joint_warnings(report["chosen"]),
            "check_poses": scoring.pose_errors(V, E_after, protocols.check_ids()),
            "verdict": state, "why": why, "excluded": list(analysis.EXCLUDED), **analysis.hand_model_of([val]),
            "rules": {"clearly_worse": scoring.CLEARLY_WORSE, "min_effect": scoring.MIN_EFFECT_DEG, "boot": scoring.BOOT, "min_poses": scoring.MIN_HELDOUT_POSES,
                      "warn_rms": scoring.WARN_RMS_DEG, "fail_rms": scoring.FAIL_RMS_DEG,
                      "joint_warn": scoring.JOINT_WARN_DEG}}


def commanded(val: Path, V: list[dict]) -> dict[str, dict[str, float]]:
    """Each pose's commanded angles, per joint: the goal the run sent the hand (meta.json
    after.target: the script's own goal; the console may still clamp it to the ranges in force,
    unrecorded), else the plan's pose (rows' `commanded`, meta q). A joint in neither is missing."""
    out = {}
    for r in V:
        meta = paths.read_json(val / "configs" / r["id"] / "meta.json") or {}
        sent = (meta.get("after") or {}).get("target") or {}
        out[r["id"]] = {j: float(v) for j, v in {**(r.get("commanded") or {}), **sent}.items()}
    return out


def steering(val: Path, V: list[dict], read) -> dict:
    """How the hand moves with the calibration in force, on the check's poses (deg, photo-solved
    angles the truth; 95 % ranges from resampling the poses, scoring.summary; every number on the
    same cells, those the reading scores):
    `steer`: true minus commanded (it goes where it is told), per joint and overall;
    `read`: true minus read from the motors (it knows where it is: the check's accuracy);
    `short`: read minus commanded, where the motors ended up against where they were sent (the part
    of `steer` the motors make; its signed `mean`, overall and per joint: negative, short of the
    target, as every check pose is approached from below);
    `worst`: the joint with the largest steering RMS among those with scoring.MIN_JOINT_VALUES values."""
    cmd = commanded(val, V)

    def sent(r, j):
        if j not in cmd[r["id"]]:
            raise ValueError(f"{r['id']}: no command for {j}")
        return cmd[r["id"]][j]
    Es = scoring.errors(V, sent)
    Er = scoring.errors(V, read)
    Es[np.isnan(Er)] = np.nan
    Er[np.isnan(Es)] = np.nan
    D = Es - Er
    idx = scoring.resamples(len(V))
    st, rd, sh = scoring.summary(Es, idx), scoring.summary(Er, idx), scoring.summary(D, idx)
    with np.errstate(invalid="ignore"):
        if np.isfinite(D).any():
            sh["mean"] = round(float(np.nanmean(D)), 2)
        for k, j in enumerate(JOINTS):
            if j in sh["joints"] and np.isfinite(D[:, k]).any():
                sh["joints"][j]["mean"] = round(float(np.nanmean(D[:, k])), 2)
    enough = [j for j, d in st["joints"].items() if d["n"] >= scoring.MIN_JOINT_VALUES]
    worst = max(enough, key=lambda j: st["joints"][j]["rms"]) if enough else None
    return {"steer": st, "read": rd, "short": sh, "worst": worst}


def check_rows(rows: list[dict]) -> list[dict]:
    """A check block's rows without its repeats (protocols.REPEAT_TAG): those the check scores."""
    return [r for r in rows if not protocols.is_repeat(r["id"])]


def in_force(val: Path, run: str, min_solved: int, measured: dict | None = None) -> dict:
    """The hand's accuracy on the check block `val` (true minus predicted, deg) with the ranges in
    force when calibration `run` was archived: after a measurement, the ones it recorded (and wrote
    to the board). `n` of the `poses` taken were solved well (`n_all` solved at all, as quick.check
    counts), `unsolved` the block's poses that were not (its plan's, taken or not). `joints`: each
    joint's RMS here against the measurement's own RMS on the same poses with the ranges it wrote
    (its `check_poses`, paired: scoring.check_joints) plus its margin, `failed` those over their
    limit, `not_measured` those the check could not tell (reported, not failed). `ok`: at least
    `min_solved` were solved well and no joint failed, nor the commanded error, nor the motor error
    (`verdict`: scoring.check_verdict, pass, warn or fail, why and what to do). `measured`: the measurement's quick.check,
    whose `after` accuracy is shown beside; `differs`: the joints it recorded whose range in force
    here is not the one it measured (the hand was not reconnected, or its file changed since)."""
    rows = analysis.rows([val])
    V_all = check_rows(rows)                                            # the repeats: never in the verdict
    V = hardstops.good(V_all)
    now = hardstops.Linear(run)
    if getattr(getattr(now, "L", None), "joint_map", None) is not None:
        # The hand reads its angles through the joint map in force: the check scores that.
        from hand_study import joint_map_fit
        now = joint_map_fit.MapModel(run, now.L.joint_map.doc)
    on_now = scoring.predictor(now)
    taken = sorted(p.parent.name for p in val.glob("configs/*/meta.json") if not protocols.is_repeat(p.parent.name))
    planned = [c["id"] for c in (json.loads((val / "plan.json").read_text()) if (val / "plan.json").exists()
                                 else {}).get("configs") or [] if not protocols.is_repeat(c["id"])] or taken
    unsolved = [p for p in planned if p not in {r["id"] for r in V}]
    joints = scoring.check_joints(scoring.errors(V, on_now),
                                  scoring.errors_of(V, (measured or {}).get("check_poses") or {}))
    failed = [j for j, d in joints.items() if d["state"] == "fail"]
    out = {"run": run, "val": val.name, "n": len(V), "n_all": len(V_all), "min_solved": min_solved,
           "poses": len(taken), "unsolved": unsolved, "joints": joints, "failed": failed,
           "not_measured": [j for j, d in joints.items() if d["state"] == "not measured"],
           "ok": len(V) >= min_solved and not failed,
           "accuracy": hardstops.accuracy(V, on_now),
           "measured_after": (measured or {}).get("after"), "differs": [], **analysis.hand_model_of([val])}
    try:
        out["steering"] = steering(val, V, on_now)
    except Exception as e:                       # never the check's verdict: reported without it
        print(f"check: steering not scored ({e!r})", file=sys.stderr)
        out["steering"] = {"error": repr(e)}
    try:
        again = [r for r in rows if protocols.is_repeat(r["id"])]
        rep = repeatability(V, hardstops.good(again), on_now)
        if rep:
            out["repeat"] = rep
        elif again:                              # repeats taken, none with both takes solved well
            out["repeat"] = {"pairs": 0, "taken": len(again)}
    except Exception as e:
        print(f"check: repeatability not scored ({e!r})", file=sys.stderr)
        out["repeat"] = {"error": repr(e)}
    if measured:
        stops = measured.get("stops") or {}
        rom = now.L.rom if hasattr(now, "map") else now.rom
        out["differs"] = sorted(j for j in measured.get("recorded") or [] if j in stops and j in rom
                                and not np.allclose(rom[j], stops[j]["new"], atol=0.05))
    out["verdict"] = scoring.check_verdict(out)
    out["ok"] = out["verdict"]["state"] != "fail"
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


def approach_sides(r: dict) -> dict[str, int]:
    """Per joint, the side a pose's last move reached it from (a row's commanded `q` and its `via`,
    meta.json): +1 from below (the via under the target), -1 from above, 0 not known (no via, or
    the via at the target: the joint came from wherever the pose before left it)."""
    via = (r.get("via") or [None])[-1] or {}
    q = r.get("commanded") or {}
    return {j: int(np.sign(round(float(v) - float(via[j]), 6))) if j in via else 0 for j, v in q.items()}


def same_side(a: dict, b: dict) -> bool:
    """Whether two takes of one pose reached every joint from the same, known side."""
    sa, sb = approach_sides(a), approach_sides(b)
    return bool(sa) and sa == sb and all(sa.values())


def repeatability(V: list[dict], R: list[dict], read) -> dict | None:
    """The same command twice: each repeat (protocols.REPEAT_TAG) against its first take, both solved
    well (deg; the photo-solved angles, the split filter on either, and on the same cells for both):
    `photo` how far apart the cameras saw the joint land (their own noise in it: two photos of one
    pose differ by about 1-2°), `read` how far apart the hand's own reading says it did (no camera
    in it); scoring.summary each, its RMS the typical gap, its signed `mean` the second take minus
    the first; `pairs`; `by_pose` each pair's photo RMS over its joints (deg). `same_side`: every
    pair reached every joint from the same side both times (night_check.repeat_poses, checks planned since it),
    so the gap is the hand's repeatability; else (the repeat came from above, the first take from
    below) it holds the backlash too."""
    first = {r["id"]: r for r in V}
    pairs = [(first[r["id"][: -len(protocols.REPEAT_TAG)]], r) for r in R if r["id"][: -len(protocols.REPEAT_TAG)] in first]
    if not pairs:
        return None
    A, B = [a for a, _ in pairs], [b for _, b in pairs]
    zero = lambda r, j: 0.0
    Ma, Mb = scoring.errors(A, zero), scoring.errors(B, zero)          # the photo angles, NaN where filtered
    Ra = np.array([[_read(read, a, j) for j in JOINTS] for a in A])
    Rb = np.array([[_read(read, b, j) for j in JOINTS] for b in B])
    Dp = Mb - Ma
    Dr = Rb - Ra
    Dr[np.isnan(Dp)] = np.nan
    Dp[np.isnan(Dr)] = np.nan
    idx = scoring.resamples(len(pairs))
    same = all(same_side(a, b) for a, b in pairs)
    out = {"pairs": len(pairs), "photo": scoring.summary(Dp, idx), "read": scoring.summary(Dr, idx),
           "same_side": same,
           "approach": ("both takes along the same approach: every joint from the same side" if same
                        else "the takes from different sides (the backlash in it)"),
           "by_pose": {a["id"]: round(float(np.sqrt(np.nanmean(d ** 2))), 2)
                       for (a, _), d in zip(pairs, Dp) if np.isfinite(d).any()}}
    with np.errstate(invalid="ignore"):
        for key, D in (("photo", Dp), ("read", Dr)):
            if np.isfinite(D).any():
                out[key]["mean"] = round(float(np.nanmean(D)), 2)     # the second take minus the first
    return out


def _read(read, r: dict, j: str) -> float:
    try:
        return float(read(r, j))
    except (ValueError, KeyError):
        return float("nan")


def add_steering(check_run: Path) -> dict:
    """A camera check run scored before steering was: its check.json gains `steering` (quick.steering
    on its check block, the calibration it was scored under). Run from the run's environment
    (STUDY_RUN: the run folder), as the check itself is."""
    f = check_run / "proposed" / "check.json"
    res = json.loads(f.read_text())
    if res.get("steering") and "error" not in res["steering"]:
        return res["steering"]
    if res.get("recheck"):
        raise SystemExit(f"{check_run.name} was checked again: its photos are the recheck's, its accuracy the first "
                         "look's; not scored")
    val = check_run / "sessions" / res["val"]
    V = hardstops.good(check_rows(analysis.rows([val])))
    now = hardstops.Linear(res["run"])
    if getattr(getattr(now, "L", None), "joint_map", None) is not None:
        from hand_study import joint_map_fit
        now = joint_map_fit.MapModel(res["run"], now.L.joint_map.doc)
    res["steering"] = steering(val, V, scoring.predictor(now))
    paths.write_json(f, res)
    return res["steering"]


if __name__ == "__main__" and len(sys.argv) > 2 and sys.argv[1] == "add-steering":
    print(json.dumps(add_steering(Path(sys.argv[2]))["steer"].get("rms")))
    sys.exit(0)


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
