"""How a hand run is scored on the fixed held-out poses (protocols.heldout) and what it accepts:
the accuracy report (RMS, median, max with n poses and n values, and a 95 % range by resampling the
poses), which ranges are written (the fit's, unless it is clearly worse than the board's, overall
and per joint), whether the measurement is accepted, and the per-joint rule of the check after a
write.

Errors are photo angle minus predicted angle (deg) on poses solved well; a joint whose two half-view
solves disagree more than hardstops.SPLIT_MAX_DEG is left out of its pose. The bootstrap resamples
poses, not values: the 17 errors of one pose share its photos and its mount. Every map is scored on
the same cells and the same resamples, so the comparisons are paired.
"""

from __future__ import annotations

import numpy as np

from hand_study.configs import JOINTS

BOOT = 2000                 # resamples of the poses
SEED = 0                    # fixed: the same run gives the same ranges every time it is scored
CLEARLY_WORSE = 0.95        # the fit loses to the board's ranges in this share of resamples: the board's stay ...
MIN_EFFECT_DEG = 0.2        # ... and by at least this much held-out RMS (below it, a difference at the noise level)
MIN_JOINT_VALUES = 6        # fewer values of a joint: no per-joint decision (the fit stays), "not measured" in a check
MIN_HELDOUT_POSES = 20      # fewer held-out poses scored: the measurement is not accepted
WARN_RMS_DEG = 3.0          # held-out RMS of the ranges written above this: accepted, with a warning
FAIL_RMS_DEG = 3.5          # above this: not accepted

# The check after a write (12 poses): a joint passes when its RMS there is at most its held-out RMS in
# the measurement plus this margin, the 99.9th percentile of how far the RMS of 12 held-out poses
# drawn at random strays above that of all of them (20 000 draws per run), the largest over the six
# ser-2161 runs with a held-out block (26-27 Nov: 192256, 230731, 005519, 150423, 162109, 182242;
# scratchpad short-protocol/scripts/margins.py, rmse-plan-1/perjoint6.py's method). One joint of an
# unchanged hand then fails a look with at most 0.1 % chance, any of the 17 with at most 1.7 % (the
# union bound); a joint over its limit is checked again on new photos and fails only when over it
# twice, which takes the photo noise's share of that further down.
CHECK_MARGIN_DEG = {
    "wrist": 0.32, "thumb_cmc": 0.84, "thumb_abd": 0.64, "thumb_mcp": 1.09, "thumb_dip": 1.47,
    "index_abd": 1.01, "index_mcp": 1.53, "index_pip": 1.34, "middle_abd": 0.83, "middle_mcp": 1.32,
    "middle_pip": 1.15, "ring_abd": 0.80, "ring_mcp": 1.69, "ring_pip": 2.02, "pinky_abd": 1.07,
    "pinky_mcp": 2.01, "pinky_pip": 1.89}


def errors(R: list[dict], predict) -> np.ndarray:
    """Poses x JOINTS errors (deg), NaN where the joint is left out (hardstops.accuracy's cells) or
    cannot be predicted (an uncalibrated joint)."""
    from hand_study.hardstops import SPLIT_MAX_DEG
    E = np.full((len(R), len(JOINTS)), np.nan)
    for i, r in enumerate(R):
        for k, j in enumerate(JOINTS):
            if (r.get("split") or {}).get(j, 0.0) <= SPLIT_MAX_DEG and j in r["measured"]:
                try:
                    E[i, k] = r["measured"][j] - predict(r, j)
                except ValueError:
                    pass
    return E


def resamples(n: int, boot: int = BOOT, seed: int = SEED) -> np.ndarray:
    """boot x n pose indices, drawn with replacement (the same for every map of one scoring)."""
    return np.random.default_rng(seed).integers(0, n, size=(boot, n)) if n else np.zeros((boot, 0), int)


def _boot_rms(E: np.ndarray, idx: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Per resample: the RMS over every value (boot,) and per joint (boot x joints; NaN: no value)."""
    sq = np.nan_to_num(E ** 2)
    has = ~np.isnan(E)
    S, C = sq[idx].sum(1), has[idx].sum(1)                      # boot x joints
    with np.errstate(invalid="ignore", divide="ignore"):
        per = np.sqrt(S / C)
        tot = np.sqrt(S.sum(1) / C.sum(1))
    return tot, per


def summary(E: np.ndarray, idx: np.ndarray | None = None) -> dict:
    """The report of one map: n poses (with a value), n values, RMS, median |error|, max |error|, the
    95 % range of the RMS (poses resampled), and the same per joint."""
    idx = resamples(len(E)) if idx is None else idx
    v = E[~np.isnan(E)]
    if not v.size:
        return {"poses": 0, "values": 0, "rms": None, "median": None, "max": None, "range95": None, "joints": {}}
    tot, per = _boot_rms(E, idx)
    out = {"poses": int((~np.isnan(E)).any(1).sum()), "values": int(v.size),
           "rms": round(float(np.sqrt(np.mean(v ** 2))), 2), "median": round(float(np.median(np.abs(v))), 2),
           "max": round(float(np.abs(v).max()), 2),
           "range95": [round(float(x), 2) for x in np.nanpercentile(tot, [2.5, 97.5])], "joints": {}}
    for k, j in enumerate(JOINTS):
        e = E[:, k][~np.isnan(E[:, k])]
        if e.size:
            col = per[:, k][~np.isnan(per[:, k])]
            out["joints"][j] = {"n": int(e.size), "rms": round(float(np.sqrt(np.mean(e ** 2))), 2),
                                "median": round(float(np.median(np.abs(e))), 2), "max": round(float(np.abs(e).max()), 2),
                                "range95": [round(float(x), 2) for x in np.percentile(col, [2.5, 97.5])]}
    return out


def worse_share(Ea: np.ndarray, Eb: np.ndarray, idx: np.ndarray) -> tuple[float, dict[str, float]]:
    """In what share of the resamples map a's RMS is above map b's: over every value, and per joint
    (the joints both have values of)."""
    ta, pa = _boot_rms(Ea, idx)
    tb, pb = _boot_rms(Eb, idx)
    per = {}
    for k, j in enumerate(JOINTS):
        ok = ~np.isnan(pa[:, k]) & ~np.isnan(pb[:, k])
        if ok.any():
            per[j] = round(float(np.mean(pa[ok, k] > pb[ok, k])), 4)
    return round(float(np.mean(ta > tb)), 4), per


def choose(R: list[dict], board, fit, changed: list[str]) -> dict:
    """Which ranges are written: the fit's (`fit`, a hardstops.Linear) for the joints it `changed`,
    unless it is clearly worse than the board's (`board`, the ranges in force) on the held-out poses
    `R`. Per joint first: a joint whose fit is worse in at least CLEARLY_WORSE of the resamples and
    by at least MIN_EFFECT_DEG of held-out RMS (and that has MIN_JOINT_VALUES values) keeps the
    board's range. Then overall: the ranges so chosen still worse than the board's over every value
    in at least CLEARLY_WORSE of them, by MIN_EFFECT_DEG too, keep the board's ranges for every joint.
    A difference under MIN_EFFECT_DEG is noise: the run's own fit is written, never mixed with the
    board's over it. Returns the errors of the maps, the shares (`worse`: the fit's per joint;
    `worse_overall`: the chosen ranges', over every value), and `keep` {joint: why}."""
    Eb = errors(R, lambda r, j: board.joint(j, r["motor"][j]))
    Ef = errors(R, lambda r, j: (fit if j in changed else board).joint(j, r["motor"][j]))
    idx = resamples(len(R))
    _, per = worse_share(Ef, Eb, idx)
    keep: dict[str, str] = {}
    def rms(E, k=None):
        v = E[~np.isnan(E)] if k is None else E[:, k][~np.isnan(E[:, k])]
        return float(np.sqrt(np.mean(v ** 2))) if v.size else 0.0
    effect = {j: rms(Ef, JOINTS.index(j)) - rms(Eb, JOINTS.index(j)) for j in changed}
    for j in changed:
        n = int((~np.isnan(Ef[:, JOINTS.index(j)])).sum())
        if n >= MIN_JOINT_VALUES and per.get(j, 0.0) >= CLEARLY_WORSE and effect[j] >= MIN_EFFECT_DEG:
            keep[j] = (f"its fit is worse than the board's range in {per[j]:.0%} of resamples, "
                       f"by {effect[j]:.2f}° held-out RMS")

    def chosen(keep):
        Ec = Ef.copy()
        for j in keep:
            Ec[:, JOINTS.index(j)] = Eb[:, JOINTS.index(j)]
        return Ec
    Ec = chosen(keep)
    overall, _ = worse_share(Ec, Eb, idx)
    if overall >= CLEARLY_WORSE and rms(Ec) - rms(Eb) >= MIN_EFFECT_DEG:
        keep = {j: f"the fit is worse than the board's ranges overall in {overall:.0%} of resamples, by "
                   f"{rms(Ec) - rms(Eb):.2f}° held-out RMS" for j in changed}
        Ec = chosen(keep)
    return {"E_board": Eb, "E_fit": Ef, "E_chosen": Ec, "idx": idx, "worse_overall": overall, "worse": per,
            "effect": {j: round(v, 3) for j, v in effect.items()}, "keep": keep}


def verdict(chosen: dict, planned: int) -> tuple[str, str | None]:
    """"ok", "warn" or "fail" for the ranges written (`chosen`, a summary) on the held-out poses, and why."""
    if chosen["poses"] < MIN_HELDOUT_POSES:
        return "fail", (f"only {chosen['poses']} of the {planned} held-out poses were scored (needs "
                        f"{MIN_HELDOUT_POSES}): the accuracy cannot be told")
    if chosen["rms"] > FAIL_RMS_DEG:
        return "fail", f"held-out RMS {chosen['rms']:.2f}° is above {FAIL_RMS_DEG:g}°"
    if chosen["rms"] > WARN_RMS_DEG:
        return "warn", f"held-out RMS {chosen['rms']:.2f}° is above {WARN_RMS_DEG:g}° (accepted)"
    return "ok", None


def line(before: dict, chosen: dict) -> str:
    """The report in one line: before -> written, n, median, 95 % range."""
    def r(s):
        return f"{s['rms']:.2f}" if s.get("rms") is not None else "-"
    rng = chosen.get("range95") or [None, None]
    return (f"held-out RMS {r(before)} -> {r(chosen)} deg on {chosen['poses']} poses ({chosen['values']} values), "
            f"median {chosen.get('median')}, 95 % range {rng[0]}-{rng[1]}")


# ---- the check after a write

def check_joints(E: np.ndarray, reference: dict[str, float | None]) -> dict[str, dict]:
    """Per joint of the check poses' errors `E` (the ranges in force): its RMS, n, the measurement's
    held-out RMS of it (`reference`), its margin and limit, and its state: "pass", "fail" (over the
    limit), "not measured" (fewer than MIN_JOINT_VALUES values: its half-view solves disagree, or its
    poses were not solved; reported, never a fail) or "no reference" (the measurement has no held-out
    RMS of it)."""
    out = {}
    for k, j in enumerate(JOINTS):
        e = E[:, k][~np.isnan(E[:, k])]
        d = {"n": int(e.size), "rms": round(float(np.sqrt(np.mean(e ** 2))), 2) if e.size else None,
             "reference": reference.get(j), "margin": CHECK_MARGIN_DEG[j]}
        if e.size < MIN_JOINT_VALUES:
            d.update(state="not measured", why=f"{e.size} of its values could be measured (needs {MIN_JOINT_VALUES})")
        elif d["reference"] is None:
            d.update(state="no reference", why="the measurement has no held-out RMS of it")
        else:
            d["limit"] = round(float(d["reference"]) + d["margin"], 2)
            d["state"] = "pass" if d["rms"] <= d["limit"] else "fail"
        out[j] = d
    return out
