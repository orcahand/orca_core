"""How a hand run is scored on the fixed held-out poses (protocols.heldout) and what it accepts:
the accuracy report (RMS, median, max with n poses and n values, and a 95 % range by resampling the
poses), which ranges are written (the fit's, unless it is clearly worse than the board's, per joint
and overall), and whether the measurement is accepted.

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
CLEARLY_WORSE = 0.95        # the fit loses to the board's ranges in this share of resamples: the board's stay
MIN_JOINT_VALUES = 6        # fewer values of a joint: no per-joint decision (the fit stays), "not measured" in a check
MIN_HELDOUT_POSES = 20      # fewer held-out poses scored: the measurement is not accepted
WARN_RMS_DEG = 3.0          # held-out RMS of the ranges written above this: accepted, with a warning
FAIL_RMS_DEG = 3.5          # above this: not accepted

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
    `R`. Per joint first: a joint whose fit is worse in at least CLEARLY_WORSE of the resamples (and
    that has MIN_JOINT_VALUES values) keeps the board's range. Then overall: the ranges so chosen
    still worse than the board's over every value in at least CLEARLY_WORSE of them keep the board's
    ranges for every joint. Returns the errors of the maps, the shares (`worse`: the fit's per joint;
    `worse_overall`: the chosen ranges', over every value), and `keep` {joint: why}."""
    Eb = errors(R, lambda r, j: board.joint(j, r["motor"][j]))
    Ef = errors(R, lambda r, j: (fit if j in changed else board).joint(j, r["motor"][j]))
    idx = resamples(len(R))
    _, per = worse_share(Ef, Eb, idx)
    keep: dict[str, str] = {}
    for j in changed:
        n = int((~np.isnan(Ef[:, JOINTS.index(j)])).sum())
        if n >= MIN_JOINT_VALUES and per.get(j, 0.0) >= CLEARLY_WORSE:
            keep[j] = f"its fit is worse than the board's range in {per[j]:.0%} of resamples"

    def chosen(keep):
        Ec = Ef.copy()
        for j in keep:
            Ec[:, JOINTS.index(j)] = Eb[:, JOINTS.index(j)]
        return Ec
    Ec = chosen(keep)
    overall, _ = worse_share(Ec, Eb, idx)
    if overall >= CLEARLY_WORSE:
        keep = {j: f"the fit is worse than the board's ranges overall in {overall:.0%} of resamples" for j in changed}
        Ec = chosen(keep)
    return {"E_board": Eb, "E_fit": Ef, "E_chosen": Ec, "idx": idx, "worse_overall": overall, "worse": per,
            "keep": keep}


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
