"""New hard-stop angles for the hand's config: orca_core's linear map unchanged, only the
joint ROM it spans (config joint_roms) refitted by least squares on the measured true angles.

orca_core: joint = lo + (m - m0) / ratio (inverted: hi - ...), with ratio = (m1 - m0) / (hi - lo)
set by its calibration from the config ROM. So after a standard calibration with the new config,
with t = (m - m0) / (m1 - m0):   joint = lo (1 - t) + hi t   (inverted: hi (1 - t) + lo t),
linear in (lo, hi). Note: the new numbers act fully only after a calibration with the new
config (it recomputes the ratio); without one only the offset moves.

    python -m hand_study.hardstops SESSION... [--run run2]    # proposed/ stops + diff + accuracy
        [--hand-id ID]     # and the hand's joint_ranges.yaml on this computer (in force at its next connect)

Within a run the ranges are staged in its proposed/joint_ranges.yaml; run_hand makes them the hand's
(promote_ranges) only once the run succeeded. With --hand-id from the command line they are made
the hand's at once.

Run with the run's STUDY_RUN (hand_study.paths), so the archived calibration and proposed/ are the
run's own. A run archived from orca_core 0.14 holds no config.yaml: the stops are the result, and
proposed/config.yaml is written only for an older run's full config.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import sys
from pathlib import Path

import numpy as np
from orca_core import hand_store
from orca_core.utils.utils import read_yaml

from hand_study import analysis, paths
from hand_study.configs import JOINTS
from hand_study.mapping import LinearMap

STUDY = analysis.STUDY
OUT = STUDY / "proposed"
RMS_MAX_PX = float(os.environ.get("STUDY_RMS_MAX_PX", "9.5"))  # worse fits (typ. 8-8.5 px; rig 330 + crop: 9.7) are vision blunders: left out
TRIM_DEG = 6.0              # per joint, residuals beyond max(this, 3 robust sigma) are dropped and refitted
SPLIT_MAX_DEG = 12.0        # a joint whose two half-view solves disagree this much is not seen: left out
MIN_SPAN = 0.4              # the motor must have covered this share of its range, else the old stops stay


def good(R: list[dict]) -> list[dict]:
    return [r for r in R if r["rms_px"] <= RMS_MAX_PX]


def t_of(L: LinearMap, j: str, m: float) -> float:
    if not L.calibrated(j):
        raise ValueError(f"{j} is not calibrated in this run")
    lo, hi = L.limits[L.motor[j]]
    return (L.unwrap(j, m) - lo) / (hi - lo)


def fit(R: list[dict], run: str) -> dict[str, dict]:
    L = LinearMap(STUDY / f"calib_{run}")
    out = {}
    rr = [r for r in good(R) if r["run"] == run]
    for j in JOINTS:
        if not L.calibrated(j):                 # orca_core holds it uncalibrated: no stops to fit
            out[j] = {"old": list(L.rom[j]), "new": list(L.rom[j]), "n": 0, "dropped": 0, "t_span": None,
                      "identifiable": False, "fit": None, "rms": None, "uncalibrated": True}
            continue
        t = np.array([t_of(L, j, r["motor"][j]) for r in rr])
        y = np.array([r["measured"][j] for r in rr])
        A = np.c_[t, 1 - t] if L.inverted[j] else np.c_[1 - t, t]
        keep = np.ones(len(y), bool)
        for _ in range(3):
            (lo, hi), *_ = np.linalg.lstsq(A[keep], y[keep], rcond=None)
            res = y - A @ [lo, hi]
            mad = 1.4826 * np.median(np.abs(res[keep] - np.median(res[keep])))
            keep = np.abs(res) <= max(TRIM_DEG, 3 * mad)
        span = float(np.ptp(t[keep])) if keep.any() else 0.0
        identifiable = span >= MIN_SPAN
        new = [round(float(lo), 1), round(float(hi), 1)] if identifiable else list(L.rom[j])
        out[j] = {"old": list(L.rom[j]), "new": new, "n": int(keep.sum()), "dropped": int((~keep).sum()),
                  "t_span": [round(float(t.min()), 2), round(float(t.max()), 2)] if len(t) else None,
                  "identifiable": identifiable, "fit": [round(float(lo), 1), round(float(hi), 1)],
                  "rms": round(float(np.sqrt(np.mean(res[keep] ** 2))), 2)}
    return out


class Linear:
    """orca_core's map for one calibration run with a given ROM (old config or new stops)."""

    def __init__(self, run: str, rom: dict[str, list[float]] | None = None):
        self.L = LinearMap(STUDY / f"calib_{run}")
        self.rom = {j: tuple(rom[j]) for j in JOINTS} if rom else self.L.rom

    def joint(self, j: str, m: float) -> float:
        lo, hi = self.rom[j]
        t = t_of(self.L, j, m)
        return hi - t * (hi - lo) if self.L.inverted[j] else lo + t * (hi - lo)

    def motor(self, j: str, q: float) -> float:
        lo, hi = self.rom[j]
        m0, m1 = self.L.limits[self.L.motor[j]]
        t = (hi - q) / (hi - lo) if self.L.inverted[j] else (q - lo) / (hi - lo)
        return m0 + t * (m1 - m0)


def accuracy(R: list[dict], predict) -> dict:
    """Per joint and overall RMS and max |true - predicted| (deg)."""
    out, allerr = {}, []
    for j in JOINTS:
        try:
            e = np.array([r["measured"][j] - predict(r, j) for r in R if (r.get("split") or {}).get(j, 0.0) <= SPLIT_MAX_DEG])
        except ValueError:                      # an uncalibrated joint: nothing to predict
            out[j] = None
            continue
        allerr.append(e)
        out[j] = {"rms": round(float(np.sqrt(np.mean(e ** 2))), 2), "max": round(float(np.abs(e).max()), 2),
                  "mean": round(float(e.mean()), 2)} if len(e) else None
    e = np.concatenate(allerr) if allerr else np.zeros(0)
    out["all"] = {"rms": round(float(np.sqrt(np.mean(e ** 2))), 2), "max": round(float(np.abs(e).max()), 2),
                  "p50": round(float(np.percentile(np.abs(e), 50)), 2),
                  "p95": round(float(np.percentile(np.abs(e), 95)), 2), "n": int(len(e))} if len(e) else None
    return out


def compare(R: list[dict], stops: dict[str, dict], lut=None) -> dict:
    """a) old config, b) new stops (linear), c) the full LUT, on the rows given (each in its own run)."""
    runs = {r["run"] for r in R}
    old = {run: Linear(run) for run in runs}
    new = {run: Linear(run, {j: stops[j]["new"] for j in JOINTS}) for run in runs}
    out = {"a_old": accuracy(R, lambda r, j: old[r["run"]].joint(j, r["motor"][j])),
           "b_new_stops": accuracy(R, lambda r, j: new[r["run"]].joint(j, r["motor"][j]))}
    if lut is not None:
        cache = {}

        def lut_pred(r, j):
            if r["id"] + r["session"] not in cache:
                cache[r["id"] + r["session"]] = lut.forward(r["commanded"])
            return cache[r["id"] + r["session"]][j]
        out["c_lut"] = accuracy(R, lut_pred)
    return out


def proposed_config(config: Path, stops: dict[str, dict]) -> tuple[str, list[str]]:
    """The config text with only the joint_roms numbers replaced, and the changed lines."""
    text = config.read_text()
    lines = text.splitlines(keepends=True)
    out, diff, in_roms, joint, idx = [], [], False, None, 0
    for line in lines:
        if re.match(r"^joint_roms:\s*$", line):
            in_roms = True
        elif in_roms and re.match(r"^\S", line):
            in_roms = False
        if in_roms:
            m = re.match(r"^  (\w+):\s*$", line)
            if m:
                joint, idx = m.group(1), 0
            m = re.match(r"^(\s*-\s*)(-?[\d.]+)(\s*)$", line)
            if m and joint in stops:
                new = stops[joint]["new"][idx]
                old = float(m.group(2))
                idx += 1
                if abs(new - old) >= 0.05:
                    nl = f"{m.group(1)}{new:g}{m.group(3)}"
                    diff.append(f"joint_roms.{joint}[{idx - 1}]: {old:g} -> {new:g}")
                    line = nl
        out.append(line)
    return "".join(out), diff


def record_ranges(hand_id: str, stops: dict[str, dict], source: str,
                  before: dict[str, list[float]] | None = None, *, stage: Path,
                  joint_map: dict | None = None) -> dict:
    """The fitted stops staged as the hand's next joint_ranges.yaml, in `stage` (the run's proposed/):
    `promote_ranges` makes them the hand's, replacing its whole file, once the run succeeded; until
    then the hand's file is untouched. Returns {path: the hand's file they are for (None: nothing to
    record), staged: the staged file, recorded, rejected: {joint: why}, gone: the joints with a
    measured range in force before (`before`: the run's, from its file or its board; default the
    file's) that the new file does not hold: they go back to the model's range}. `joint_map`
    (joint_map_fit.fit's document) is staged beside the ranges; `map`: whether it was."""
    # TODO(quality gate): which joints may be recorded is not decided yet; until it is, every
    # joint the fit identifies (motor span >= MIN_SPAN) is, unless its fit is not a range.
    roms, rejected = {}, {}
    for j, s in stops.items():
        if not s["identifiable"]:
            continue
        lo, hi = s["new"]
        if np.isfinite(lo) and np.isfinite(hi) and lo < hi:
            roms[j] = s["new"]
        else:
            rejected[j] = f"the fit gives [{lo}, {hi}], not a range"
            print(f"warning: {j} left out of the joint ranges: {rejected[j]}", file=sys.stderr)
    folder = hand_folder(hand_id)
    if before is None:
        before = (read_yaml(folder / hand_store.JOINT_RANGES_FILE) or {}).get("joint_roms") or {}
    before = set(before)
    Path(stage).mkdir(parents=True, exist_ok=True)
    staged = hand_store.write_joint_ranges(stage, roms, source=source, joint_map=joint_map) if roms else None
    return {"path": str(folder / hand_store.JOINT_RANGES_FILE) if staged else None,
            "staged": str(staged) if staged else None, "recorded": sorted(roms), "rejected": rejected,
            "map": bool(staged and joint_map),
            "gone": sorted(before - set(roms)) if staged else []}


def promote_ranges(run: Path, hand_id: str) -> Path | None:
    """The ranges run `run` staged (record_ranges, its proposed/joint_ranges.yaml) made the hand's
    joint_ranges.yaml, whole and at once (the same bytes: its source names the rig and the run).
    None when the run staged none: the hand's file is left as it is."""
    from orca_core.utils.utils import write_bytes_atomic
    staged = Path(run) / "proposed" / hand_store.JOINT_RANGES_FILE
    if not staged.is_file():
        return None
    target = hand_folder(hand_id) / hand_store.JOINT_RANGES_FILE
    write_bytes_atomic(str(target), staged.read_bytes())
    return target


def ranges_before(run: str) -> dict[str, list[float]] | None:
    """The measured ranges in force when calibration `run` was archived (its hand_map.yaml: from the
    hand's file or its board), None for an older archive without one."""
    from hand_study.mapping import HAND_MAP, measured_in_force
    ran = read_yaml(STUDY / f"calib_{run}" / HAND_MAP)
    return measured_in_force(ran) if ran else None


def ranges_summary(rec: dict) -> str:
    """One line for the operator: what joint_ranges.yaml holds now and what it no longer holds."""
    if not rec["path"]:
        return "no joint ranges recorded" + (f" (left out: {', '.join(rec['rejected'])})" if rec["rejected"] else "")
    return (f"joint ranges recorded for {', '.join(rec['recorded'])} (staged in {rec.get('staged')}; "
            f"they replace {rec['path']} once the run succeeded)"
            + (f"; left out: {', '.join(rec['rejected'])}" if rec["rejected"] else "")
            + (f"; no longer in the file (back to the model's): {', '.join(rec['gone'])}" if rec["gone"] else ""))


def measured_by() -> str:
    """What measured the stops, for joint_ranges.yaml's source: the rig and the run."""
    info = paths.run_info()
    return f"camera rig {info['rig']}, run {STUDY.name}" if info.get("rig") else "camera rig"


def hand_folder(hand_id: str) -> Path:
    folder = hand_store.hand_dir(hand_id)
    if not folder.is_dir():
        raise ValueError(f"no hand {hand_id} on this computer ({folder}): connect it once first")
    return folder


def main(sessions: list[Path], run: str, lut_path: Path | None = None, hand_id: str | None = None) -> dict:
    if hand_id:
        hand_folder(hand_id)
    R = analysis.rows(sessions)
    stops = fit(R, run)
    L = LinearMap(STUDY / f"calib_{run}")
    jmap, jmap_info = map_for(R, run, stops, L)
    OUT.mkdir(exist_ok=True)
    cfg = STUDY / f"calib_{run}" / "config.yaml"
    if cfg.exists():
        text, diff = proposed_config(cfg, stops)
        (OUT / "config.yaml").write_text(text)
    else:
        diff = [f"joint_roms.{j}[{k}]: {s['old'][k]:g} -> {s['new'][k]:g}" for j, s in stops.items()
                for k in (0, 1) if abs(s["new"][k] - s["old"][k]) >= 0.05]
    (OUT / "config.diff.txt").write_text("\n".join(diff) + "\n")
    lut = None
    if lut_path and lut_path.exists():
        from hand_study.lut import Lut
        lut = Lut.load(lut_path)
    out = {"run": run, "sessions": [s.name for s in sessions], "n": len(R), "min_span": MIN_SPAN, "stops": stops, "diff": diff,
           "train": compare(R, stops, lut), "inverted": L.inverted, **analysis.hand_model_of(sessions)}
    out.update(jmap_info)
    if jmap:
        out["joint_map"] = jmap
    paths.write_json(OUT / "hardstops.json", out)
    if hand_id:
        out["joint_ranges"] = record_ranges(hand_id, stops, source_of(out), before=ranges_before(run), stage=OUT,
                                            **({"joint_map": out["joint_map"]} if out.get("joint_map") else {}))
        paths.write_json(OUT / "hardstops.json", out)
    return out


def recordable(s: dict) -> bool:
    """Whether a joint's fitted stops are recorded (record_ranges' rule)."""
    lo, hi = s["new"]
    return bool(s["identifiable"]) and bool(np.isfinite(lo) and np.isfinite(hi) and lo < hi)


def map_for(R: list[dict], run: str, stops: dict[str, dict], L) -> tuple[dict | None, dict]:
    """The run's joint map (hand_study.joint_map_fit) to stage with its ranges, and what to say about
    it in hardstops.json. A joint whose range is not recorded keeps the board's straight line in the
    map. The ranges stay the straight-line fit: an older orca_core reads them alone (the map's own
    range ends as lines would cost it ~1.1 deg held-out, 13 runs); the map's ends (its angles at the
    motor's stops, the other joints at rest) are noted per joint as `map_ends`, and orca_core keeps
    every commanded motor within its travel, so a range end the map cannot reach is met as nearly as
    the travel allows. None (and `joint_map_error`) when no map is fitted."""
    from hand_study import joint_map_fit
    if not joint_map_fit.ENABLED:
        return None, {}
    try:
        jm = joint_map_fit.fit(R, run, stops)
    except joint_map_fit.FitError as exc:
        print(f"warning: no joint map for {run}: {exc}; its ranges are recorded as straight lines",
              file=sys.stderr)
        return None, {"joint_map_error": str(exc)}
    recorded = {j for j, s in stops.items() if recordable(s)}
    doc = joint_map_fit.with_board_rows(jm["doc"], L, set(JOINTS) - recorded)
    if doc is None:
        return None, {"joint_map_linear": jm["linear"]}
    ends = joint_map_fit.ranges_at_stops(doc)
    for j in sorted(recorded - set(jm["linear"])):
        stops[j]["map_ends"] = ends[j]
    return doc, {"joint_map_linear": jm["linear"], "joint_map_shrunk": jm["coupling_shrunk"]}


def source_of(fit: dict) -> str:
    """joint_ranges.yaml's source for a fit (hardstops.json): the rig, the run, its sessions, its calibration,
    the hand model its solves fitted (none named: the bones only, before the skin)."""
    return (f"{measured_by()}, sessions {', '.join(fit['sessions'])}, calibration {fit['run']}"
            + (f", hand model {fit['hand_model']}" if fit.get("hand_model") else ""))


_UNSET = object()


def keep_board(fit: dict, keep: dict[str, str], hand_id: str, joint_map=_UNSET) -> dict:
    """The fit `fit` (hardstops.json) with the joints in `keep` ({joint: why}) back on the range in force
    before the run (the board's): each one's `new` becomes its `old`, its fitted range kept as `fit`
    and why as `kept`; the ranges staged again (record_ranges) and hardstops.json written. Returns it.
    `joint_map`: the map to stage (quick.check's `joint_map`, the one it scored: None for none);
    default the fit's with the kept joints on the board's straight lines."""
    stops = {j: ({**s, "fit": s["new"], "new": list(s["old"]), "kept": keep[j]} if j in keep else s)
             for j, s in fit["stops"].items()}
    out = {**fit, "stops": stops, "kept": keep}
    if joint_map is not _UNSET:
        out["joint_map"] = joint_map
    elif fit.get("joint_map"):
        # The kept joints' rows become the board's straight lines; the rest of the map stays.
        from hand_study import joint_map_fit
        out["joint_map"] = joint_map_fit.with_board_rows(fit["joint_map"], LinearMap(STUDY / f"calib_{fit['run']}"),
                                                         keep)
    out["joint_ranges"] = record_ranges(hand_id, stops, source_of(out), before=ranges_before(fit["run"]), stage=OUT,
                                        **({"joint_map": out["joint_map"]} if out.get("joint_map") else {}))
    paths.write_json(OUT / "hardstops.json", out)
    return out


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("sessions", type=Path, nargs="+")
    p.add_argument("--run", default="run2")
    p.add_argument("--lut", type=Path)
    p.add_argument("--hand-id", help="record the stops as this hand's joint_ranges.yaml on this computer")
    a = p.parse_args()
    o = main(a.sessions, a.run, a.lut, a.hand_id)
    for j, s in o["stops"].items():
        print(f"{j:12s} {s['old']} -> {s['new']}  rms {s['rms']}  n {s['n']}  t {s['t_span']}")
    print("old", o["train"]["a_old"]["all"], "new", o["train"]["b_new_stops"]["all"])
    print("\n".join(o["diff"]))
    if a.hand_id:
        print(ranges_summary(o["joint_ranges"]))
        if paths.RUN_ENV not in os.environ:     # on its own: the operator's run, made the hand's now
            print(f"now the hand's: {promote_ranges(STUDY, a.hand_id)}")
