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

import math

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

# A joint's report warns (verdict unchanged) over this held-out RMS: the most of six reference runs of hand-A
# (26-27 Nov; worst pose and outlier runs left out) plus 1.0 deg, per joint as they differ (0.6-4.5 deg).
JOINT_WARN_DEG = {
    "wrist": 1.72, "thumb_cmc": 2.99, "thumb_abd": 2.54, "thumb_mcp": 3.73, "thumb_dip": 4.61,
    "index_abd": 2.91, "index_mcp": 4.49, "index_pip": 3.79, "middle_abd": 3.14, "middle_mcp": 4.26,
    "middle_pip": 4.37, "ring_abd": 2.63, "ring_mcp": 4.91, "ring_pip": 4.01, "pinky_abd": 3.37,
    "pinky_mcp": 5.49, "pinky_pip": 5.48}

# A check (12 poses) passes a joint at most this over the measurement's RMS on the same poses: from 20 paired
# repeats per joint on hand-A (|mean| + 3.09 sd, or the largest + 0.2); one over it is checked again.
CHECK_MARGIN_CAP_DEG = 2.0      # 4 Dec: good maps' checks were at most 1.79 over; a bad map's 2.86 passed 2.95
CHECK_MARGIN_DEG = {j: min(m, CHECK_MARGIN_CAP_DEG) for j, m in {
    "wrist": 0.5, "thumb_cmc": 2.25, "thumb_abd": 1.4, "thumb_mcp": 1.7, "thumb_dip": 2.95,
    "index_abd": 1.05, "index_mcp": 1.8, "index_pip": 2.45, "middle_abd": 1.7, "middle_mcp": 1.5,
    "middle_pip": 2.65, "ring_abd": 1.15, "ring_mcp": 2.75, "ring_pip": 2.95, "pinky_abd": 2.15,
    "pinky_mcp": 3.45, "pinky_pip": 2.6}.items()}

# A check's commanded error (photo minus commanded), at one decimal as the end page shows it: warns over WARN; over
# FAIL the hand is set aside, no map failure (Diego, 4 Dec). Checks of measured maps here (26): 2.22-3.79 deg.
CHECK_STEER_WARN_DEG = 4.2
CHECK_STEER_FAIL_DEG = 4.9
STEER_MIN_POSES = 6             # fewer poses with a command error (or a motor error): it is not judged
# A motor error (read minus commanded) over this, at one decimal, fails the check whatever the commanded error: a
# re-measure does not fix it, the hand is set aside (Diego, 4 Dec). Checks here: 1.48-2.61 deg.
MOTOR_HIGH_DEG = 3.5


def predictor(m):
    """`m` as errors' predict(r, j): a map of rows (joint_map_fit.MapModel: the joint map needs every
    motor of the pose) or of one motor (hardstops.Linear)."""
    if hasattr(m, "joint_of_row"):
        return lambda r, j: m.joint_of_row(j, r)
    return lambda r, j: m.joint(j, r["motor"][j])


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


def choose(R: list[dict], board, fit, changed: list[str], per_joint: bool = True) -> dict:
    """Which ranges are written: the fit's (`fit`, a hardstops.Linear) for the joints it `changed`,
    unless it is clearly worse than the board's (`board`, the ranges in force) on the held-out poses
    `R`. Per joint first: a joint whose fit is worse in at least CLEARLY_WORSE of the resamples and
    by at least MIN_EFFECT_DEG of held-out RMS (and that has MIN_JOINT_VALUES values) keeps the
    board's range. Then overall: the ranges so chosen still worse than the board's over every value
    in at least CLEARLY_WORSE of them, by MIN_EFFECT_DEG too, keep the board's ranges for every joint.
    A difference under MIN_EFFECT_DEG is noise: the run's own fit is written, never mixed with the
    board's over it. Returns the errors of the maps, the shares (`worse`: the fit's per joint;
    `worse_overall`: the chosen ranges', over every value), and `keep` {joint: why}. `per_joint`
    False: the overall test only (a coupled joint map is one piece: no joint of it is swapped for the
    board's)."""
    on_board, fitted = predictor(board), predictor(fit)
    Eb = errors(R, on_board)
    Ef = errors(R, lambda r, j: (fitted if j in changed else on_board)(r, j))
    idx = resamples(len(R))
    _, per = worse_share(Ef, Eb, idx)
    keep: dict[str, str] = {}
    def rms(E, k=None):
        v = E[~np.isnan(E)] if k is None else E[:, k][~np.isnan(E[:, k])]
        return float(np.sqrt(np.mean(v ** 2))) if v.size else 0.0
    effect = {j: rms(Ef, JOINTS.index(j)) - rms(Eb, JOINTS.index(j)) for j in changed}
    for j in (changed if per_joint else ()):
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


def joint_warnings(chosen: dict) -> dict[str, dict]:
    """The joints of the ranges written (`chosen`, a summary) whose held-out RMS is above their
    JOINT_WARN_DEG: {joint: {rms, level}}. A warning in the report, never a fail."""
    return {j: {"rms": d["rms"], "level": JOINT_WARN_DEG[j]} for j, d in (chosen.get("joints") or {}).items()
            if d.get("rms") is not None and d["rms"] > JOINT_WARN_DEG[j]}


def line(before: dict, chosen: dict) -> str:
    """The report in one line: before -> written, n, median, 95 % range."""
    def r(s):
        return f"{s['rms']:.2f}" if s.get("rms") is not None else "-"
    rng = chosen.get("range95") or [None, None]
    return (f"held-out RMS {r(before)} -> {r(chosen)} deg on {chosen['poses']} poses ({chosen['values']} values), "
            f"median {chosen.get('median')}, 95 % range {rng[0]}-{rng[1]}")


# ---- the check after a write

def check_joints(E: np.ndarray, R: np.ndarray) -> dict[str, dict]:
    """Per joint, the check poses' errors `E` (the ranges in force) against the measurement's errors
    `R` on the same poses (row by row; NaN where it has none) with the ranges it wrote, paired: on
    the poses both have a value of, the check's RMS (`rms`, `n`) and the measurement's (`reference`),
    the margin and limit (reference + margin), and the state: "pass", "fail" (over the limit), "not
    measured" (the check has fewer than MIN_JOINT_VALUES values: its half-view solves disagree, or its
    poses were not solved; reported, never a fail) or "no reference" (fewer than MIN_JOINT_VALUES
    paired with the measurement's; reported, never a fail)."""
    out = {}
    for k, j in enumerate(JOINTS):
        mine = ~np.isnan(E[:, k])
        both = mine & ~np.isnan(R[:, k])
        e, r = E[both, k], R[both, k]
        d = {"n": int(both.sum()), "n_check": int(mine.sum()), "margin": CHECK_MARGIN_DEG[j],
             "rms": round(float(np.sqrt(np.mean(e ** 2))), 2) if e.size else None,
             "reference": round(float(np.sqrt(np.mean(r ** 2))), 2) if r.size else None}
        if mine.sum() < MIN_JOINT_VALUES:
            m = E[mine, k]
            d.update(rms=round(float(np.sqrt(np.mean(m ** 2))), 2) if m.size else None, state="not measured",
                     why=f"{int(mine.sum())} of its values could be measured (needs {MIN_JOINT_VALUES})")
        elif both.sum() < MIN_JOINT_VALUES:
            m = E[mine, k]
            d.update(rms=round(float(np.sqrt(np.mean(m ** 2))), 2), state="no reference",
                     why=f"the measurement has {int(both.sum())} of these poses' values of it (needs {MIN_JOINT_VALUES})")
        else:
            d["limit"] = round(d["reference"] + d["margin"], 2)
            d["state"] = "pass" if d["rms"] <= d["limit"] else "fail"
        out[j] = d
    return out


def judge_joint(d: dict) -> dict:
    """One joint of a check (check_joints' entry) judged again with CHECK_MARGIN_DEG as it is now: its
    margin, limit and state from its RMS (the latest look's) and its reference. A joint without a
    reference, or not measured, is left as it was."""
    j = d.get("joint")
    if d.get("state") not in ("pass", "fail") or d.get("rms") is None or d.get("reference") is None or j is None:
        return d
    margin = CHECK_MARGIN_DEG[j]
    limit = round(d["reference"] + margin, 2)
    return {**d, "margin": margin, "limit": limit, "state": "pass" if d["rms"] <= limit else "fail"}


def rejudge(res: dict) -> dict:
    """A check's result (quick.in_force, as archived in check.json) judged with the rules as they are
    now: each joint's limit (judge_joint), `failed`, `verdict` (check_verdict) and `ok`. An archived
    check judged under older margins is judged here as a new one would be."""
    joints = {j: {k: v for k, v in judge_joint({**d, "joint": j}).items() if k != "joint"}
              for j, d in (res.get("joints") or {}).items()}
    out = {**res, "joints": joints, "failed": [j for j, d in joints.items() if d.get("state") == "fail"]}
    out["verdict"] = check_verdict(out)
    out["ok"] = out["verdict"]["state"] != "fail"
    return out


REMEASURE = "remeasure"        # check_verdict's actions: the map in force failed (a joint over its limit), measure again
SET_ASIDE = "set_aside"        # the motor or the commanded error is too high: set the hand aside and tell Diego
CHECK_AGAIN = "check_again"    # too few poses solved well: the photos, not the hand


def check_verdict(res: dict) -> dict:
    """The camera check's verdict from its numbers (quick.in_force; after its re-check, night.check):
    `state` "fail", "warn" or "pass"; `fail` why it failed and `look_at` what to look at, each a list of
    plain lines; `action` what to do first about a fail.

    Fails (Diego, 4 Dec): a joint over its limit after its re-check (the map in force failed:
    `map_fail`, the only map failure), the commanded error over CHECK_STEER_FAIL_DEG (`steer_high`) and
    the motor error over MOTOR_HIGH_DEG whatever the commanded error (`motor_high`), fewer than
    `min_solved` poses solved well. The action, first match: CHECK_AGAIN (too few poses: the numbers
    are not to be trusted, the photos are what to fix), SET_ASIDE (the commanded or the motor error is
    too high: the hand does not ship, a re-measure is not the fix; with a map fail too, both are said
    and the hand is still set aside first), REMEASURE (the map failed). `map_fail`, `steer_high` and
    `motor_high` are False under CHECK_AGAIN (what is over its level is said, for the check taken
    again to decide), so such a check never counts as a failed map nor sets the hand aside.
    Warns: the commanded error over CHECK_STEER_WARN_DEG, a joint over its limit on the first photos only.
    A joint near its limit is the end page's amber, not a warning: every check of hand-E and hand-B has
    one. `steer` and `motor` the errors judged (None: not scored, or on fewer than STEER_MIN_POSES)."""
    fail, look = [], []
    joints = res.get("joints") or {}
    st = res.get("steering") if isinstance(res.get("steering"), dict) and not res["steering"].get("error") else {}

    def judged_rms(key):                       # an overall RMS of the steering on enough poses, else None
        d = st.get(key)
        return d.get("rms") if isinstance(d, dict) and (d.get("poses") or 0) >= STEER_MIN_POSES else None
    rms, motor = judged_rms("steer"), judged_rms("short")
    shown = shown_deg(rms) if rms is not None else None          # judged as the end page shows and colours it
    short = (st.get("short") or {}).get("rms") if isinstance(st.get("short"), dict) else None
    read = (st.get("read") or {}).get("rms") if isinstance(st.get("read"), dict) else None
    parts = ", ".join(x for x in (f"reading error {read:.2f}°" if read is not None else "",
                                  f"motor error {short:.2f}°" if short is not None else "") if x)
    few = res.get("n") is not None and res.get("min_solved") is not None and res["n"] < res["min_solved"]
    motor_over = motor is not None and shown_deg(motor) > MOTOR_HIGH_DEG
    motor_high = motor_over and not few                         # too few poses: check again first, then judge it
    over = [j for j in res.get("failed") or [] if j in joints]
    if over:
        fail.append(f"{', '.join(_joint_over(j, joints[j]) for j in over)}: the map in force is off there")
    steer_over = shown is not None and shown > CHECK_STEER_FAIL_DEG
    steer_high = steer_over and not few
    if steer_over:
        fail.append(f"commanded error {rms:.2f}° is over {CHECK_STEER_FAIL_DEG:g}°" + (f" ({parts})" if parts else "")
                    + ("" if steer_high else ": on too few poses solved well to decide; the check again tells"))
    if motor_over:
        fail.append(f"motor error {motor:.2f}° is over {MOTOR_HIGH_DEG:g}°: " + (
            "the motors do not reach their targets (tendons, backlash or a motor); measuring again does not fix that"
            if motor_high else "on too few poses solved well to decide; the check again tells"))
    if few:
        fail.append(f"only {res['n']} of the check's {res.get('poses')} poses were solved well (needs {res['min_solved']})")
    map_fail = bool(over) and not few
    action = CHECK_AGAIN if few else SET_ASIDE if motor_high or steer_high else REMEASURE if map_fail else None
    if shown is not None and CHECK_STEER_WARN_DEG < shown <= CHECK_STEER_FAIL_DEG:
        look.append(f"commanded error {rms:.2f}° is over {CHECK_STEER_WARN_DEG:g}°" + (f" ({parts})" if parts else ""))
    again = [j for j, d in joints.items() if d.get("state") == "pass" and d.get("first")]
    if again:
        look.append(f"{', '.join(again)}: over {'its' if len(again) == 1 else 'their'} limit on the first photos, "
                    "within it on new ones")
    state = "fail" if fail else "warn" if look else "pass"
    return {"state": state, "fail": fail, "look_at": look, "action": action, "map_fail": map_fail,
            "steer_high": steer_high, "motor_high": motor_high, "steer": rms, "steer_scored": rms is not None, "motor": motor,
            "rules": {"steer_warn": CHECK_STEER_WARN_DEG, "steer_fail": CHECK_STEER_FAIL_DEG,
                      "margin_cap": CHECK_MARGIN_CAP_DEG, "motor_high": MOTOR_HIGH_DEG}}


def shown_deg(v: float) -> float:
    """`v` at one decimal, half up, as the end page shows it (JavaScript's Math.round): 4.25 is 4.3."""
    return math.floor(float(v) * 10 + 0.5) / 10


def _joint_over(j: str, d: dict) -> str:
    first = d.get("first") or {}
    return (f"{j} {d.get('rms')}° over its limit {d.get('limit')}° (the measurement's {d.get('reference')}° + "
            f"{d.get('margin')}°" + (f"; first look {first.get('rms')}°" if first.get("rms") is not None else "") + ")")


def pose_errors(R: list[dict], E: np.ndarray, ids) -> dict[str, dict[str, float]]:
    """The errors `E` (rows of `R`) of the poses `ids` as {pose: {joint: error}} (the cells with a value)."""
    keep = set(ids)
    return {r["id"]: {j: round(float(E[i, k]), 3) for k, j in enumerate(JOINTS) if not np.isnan(E[i, k])}
            for i, r in enumerate(R) if r["id"] in keep}


def errors_of(R: list[dict], poses: dict[str, dict[str, float]]) -> np.ndarray:
    """pose_errors' {pose: {joint: error}} as rows of `R` (NaN where a pose or joint has none)."""
    E = np.full((len(R), len(JOINTS)), np.nan)
    for i, r in enumerate(R):
        for k, j in enumerate(JOINTS):
            if j in (poses.get(r["id"]) or {}):
                E[i, k] = poses[r["id"]][j]
    return E
