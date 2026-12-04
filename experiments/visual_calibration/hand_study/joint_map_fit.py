"""The hand's coupled hinge joint map (orca_core.joint_map), fitted on the short block beside its
hard stops (hardstops.fit), and scored like them.

The map's shape is shared across hands (joint_map_shape.yaml: which motors move which joint, how its
flexors bend either side of rest, learned on earlier hands' short blocks, their references solved on
skin as the rig solves them; its `provenance` says which runs and how they scored); each run fits only what
today's ranges fit, an offset and a gain per joint on that shape, plus small deviations of its own
coupling held near the shape by a ridge. Per joint, on the run's good short-block rows (production
trimming, hardstops.TRIM_DEG):

    q_j = a + b * phi_j(s) + sum_d dev_d * f_d(s),    phi_j(s) = (s_j - k_j) + sum_t g_t * f_t(s)

s: every motor's share of its calibrated travel, oriented like its joint (0 at the low stop, 1 at the
high one); k_j: the joint's rest share in the ranges in force when the run calibrated; f: (s_p - k_p)
("lin") or min(s_p - k_p, 0) ("hinge"). On a left hand a term flips sign when exactly one of (joint,
partner) is lateral (the shape's `mirror`): the shape is kept in the right hand's frame. Folded, the
run's map is orca_core's document: offset plus lin and hinge terms in degrees per share.

A joint the fit cannot use (too little motor span, a gain that is not positive, an own slope flatter
than orca_core.joint_map.MIN_OWN_SLOPE on either side of rest) gets the straight line of its stops
(hardstops.fit's `new`); so does a joint kept on the board's range (``with_board_rows``).

Measured on 13 runs of 3 hands (1 Dec 2026): held-out RMS 3.18 -> 2.35 deg with
the shape from the other hands, every run better. On skin references (the rig's, skin only since 30
Nov), the shape learned on the other two hands' skin runs beats the earlier bones shape on every hand,
pooled 2.35 -> 2.23 deg (-0.13 [-0.20, -0.05]). Its own hinges are floored (the shape's provenance
says by what rule) so the fits keep each joint in the map more often: unfloored, thumb_dip fell back to
its straight line. That fallback (MIN_OWN_SLOPE) is what keeps every joint commandable, floor or not.
The bones shape stays as joint_map_shape_bones.yaml
for the maps that name it (``shape_by_id``); new fits use joint_map_shape.yaml. ``STUDY_JOINT_MAP=0``
turns the map off (ranges only, as before).
"""

from __future__ import annotations

import os
from functools import lru_cache
from pathlib import Path

import numpy as np
import yaml

from hand_study import hardstops
from hand_study.configs import JOINTS

SHAPE_FILE = Path(__file__).with_name("joint_map_shape.yaml")      # new fits: the skin shape
SHAPE_FILES = sorted(Path(__file__).parent.glob("joint_map_shape*.yaml"))   # every shape a map may name
ENABLED = os.environ.get("STUDY_JOINT_MAP", "1") != "0"


class FitError(ValueError):
    """The run's joint map cannot be fitted (the ranges are recorded without one)."""


@lru_cache(maxsize=4)
def load_shape(path: str | None = None) -> dict:
    shape = yaml.safe_load(Path(path or SHAPE_FILE).read_text())
    return {**shape, "id": shape_id(shape)}


def shape_by_id(shape_id_: str) -> dict:
    """The shape a map document names (its ``shape``), from any shape file kept here.

    Raises:
        KeyError: no shape kept here has that id."""
    for path in SHAPE_FILES:
        shape = load_shape(str(path))
        if shape["id"] == shape_id_:
            return shape
    raise KeyError(f"no joint map shape {shape_id_!r} in {SHAPE_FILE.parent}")


def shape_id(shape: dict) -> str:
    """The shape's name and a hash of what it holds (kind, mirror, ridge, terms): a map names
    exactly the shape it was fitted with, whatever the file is called."""
    import hashlib
    import json
    content = {k: shape.get(k) for k in ("kind", "mirror", "ridge", "joints")}
    digest = hashlib.sha256(json.dumps(content, sort_keys=True).encode()).hexdigest()[:12]
    return f"{shape.get('shape') or 'shape'}#{digest}"


def side_of(run: str) -> int:
    """-1 for a left hand, +1 for a right one, as the run's calibration archive names its model
    (hand_map.yaml's model, an older archive's config.yaml type).

    Raises:
        FitError: the archive does not say (the lateral terms' signs would be a guess)."""
    calib = hardstops.STUDY / f"calib_{run}"
    for name, key in (("hand_map.yaml", "model"), ("config.yaml", "type")):
        f = calib / name
        if f.exists():
            v = str((yaml.safe_load(f.read_text()) or {}).get(key) or "").lower()
            if "left" in v:
                return -1
            if "right" in v:
                return 1
    raise FitError(f"calibration {run} does not say whether the hand is a left or a right one")


def shares(L, r: dict) -> dict:
    """Each calibrated joint's motor share in row `r` (None: not calibrated)."""
    out = {}
    for j in JOINTS:
        try:
            t = hardstops.t_of(L, j, r["motor"][j])
        except (ValueError, KeyError):
            out[j] = None
            continue
        out[j] = 1.0 - t if L.inverted[j] else t
    return out


def rest_share(L, j: str) -> float:
    lo, hi = L.rom[j]
    return (0.0 - lo) / (hi - lo)


def _col(kind: str, p: str, S: np.ndarray, k: dict) -> np.ndarray:
    x = np.nan_to_num(S[:, JOINTS.index(p)] - k[p])
    return x if kind == "lin" else np.minimum(x, 0.0)


def _sign(j: str, p: str, side: int, mirror) -> float:
    return -1.0 if side < 0 and ((j in mirror) + (p in mirror)) % 2 else 1.0


def _line_row(lo: float, hi: float, k: float) -> tuple[float, float]:
    """(offset, own slope) of the straight line through lo at share 0 and hi at share 1."""
    return lo + k * (hi - lo), hi - lo


def fit(R: list[dict], run: str, stops: dict[str, dict], shape: dict | None = None) -> dict:
    """The run's joint map (orca_core.joint_map document, under `doc`) from its good short-block rows `R`,
    with `stops` (hardstops.fit) for the joints the map cannot fit (`linear`: {joint: why})."""
    from orca_core.joint_map import FORMAT, KIND, MAX_COUPLING, MIN_OWN_SLOPE, coupling_of
    shape = shape or load_shape()
    L = hardstops.LinearMap(hardstops.STUDY / f"calib_{run}")
    side, mirror, lam = side_of(run), set(shape.get("mirror") or []), float(shape.get("ridge") or 0.0)
    rr = [r for r in hardstops.good(R) if r["run"] == run]
    joints = [j for j in JOINTS if L.calibrated(j)]
    k = {j: rest_share(L, j) for j in JOINTS}
    S = np.array([[np.nan if (v := shares(L, r)[j]) is None else v for j in JOINTS] for r in rr]) \
        if rr else np.zeros((0, len(JOINTS)))
    offsets, lin, hinge, linear = {}, {j: {} for j in joints}, {j: {} for j in joints}, {}

    def add(part, j, p, w):
        part[j][p] = part[j].get(p, 0.0) + float(w)

    for j in joints:
        jj = JOINTS.index(j)
        spec = (shape.get("joints") or {}).get(j) or {}
        y = np.array([r["measured"].get(j, np.nan) for r in rr], float)
        m = ~np.isnan(S[:, jj]) & ~np.isnan(y) if len(rr) else np.zeros(0, bool)
        why = None
        if m.sum() < 5:
            why = "too few rows"
        else:
            terms = [(kind, p, float(g)) for kind, p, g in spec.get("shape") or [] if L.calibrated(p)]
            devs = [(kind, p) for kind, p in spec.get("deviations") or [] if L.calibrated(p)]
            Sm = S[m]
            phi = Sm[:, jj] - k[j]
            for kind, p, g in terms:
                phi = phi + g * _sign(j, p, side, mirror) * _col(kind, p, Sm, k)
            D = np.column_stack([_sign(j, p, side, mirror) * _col(kind, p, Sm, k) for kind, p in devs]) \
                if devs else np.zeros((m.sum(), 0))
            X = np.column_stack([np.ones(m.sum()), phi, D])
            p_, keep = _trimmed_ridge(X, y[m], lam, 2)
            a, b, d = p_[0], p_[1], p_[2:]
            if not (stops.get(j) or {}).get("identifiable"):
                # hardstops' rule (MIN_SPAN of its motor travel): the same joints as its ranges.
                why = "its range is not identifiable from these rows (hardstops.fit)"
            elif b <= 0:
                why = "its gain on the shape is not positive"
            else:
                offsets[j] = float(a)
                add(lin, j, j, b)
                for kind, p, g in terms:
                    add(lin if kind == "lin" else hinge, j, p, b * g * _sign(j, p, side, mirror))
                for (kind, p), w in zip(devs, d):
                    add(lin if kind == "lin" else hinge, j, p, w * _sign(j, p, side, mirror))
                own_hi = lin[j][j]
                own_lo = own_hi + hinge[j].get(j, 0.0)
                if min(own_hi, own_lo) < MIN_OWN_SLOPE:
                    why = f"its own slope would be {min(own_hi, own_lo):.1f} deg per share on one side of rest"
        if why:
            lo, hi = stops[j]["new"] if j in stops else L.rom[j]
            if not (np.isfinite(lo) and np.isfinite(hi) and lo < hi):
                lo, hi = L.rom[j]                  # not a range (record_ranges leaves it out): the board's
            offsets[j], slope = _line_row(float(lo), float(hi), k[j])
            lin[j], hinge[j] = {j: slope}, {}
            linear[j] = why
    doc = {"format": FORMAT, "kind": KIND, "shape": shape.get("id") or shape_id(shape),
           "knots": {j: float(k[j]) for j in joints}, "offsets": offsets,
           "lin": {j: v for j, v in lin.items() if v}, "hinge": {j: v for j, v in hinge.items() if v}}
    # Terms on a joint without a row (not calibrated in this run) cannot be evaluated: none are made above.
    doc, shrunk = _invertible(doc, MAX_COUPLING, coupling_of)
    return {"doc": doc, "linear": linear, "side": "left" if side < 0 else "right", "n": len(rr),
            "coupling_shrunk": shrunk}


def _invertible(doc: dict, limit: float, coupling_of) -> tuple[dict, float | None]:
    """`doc` with its coupling (every term but each joint's own) scaled down just enough to stay
    invertible with margin (orca_core.joint_map.MAX_COUPLING: 0.95 of it), and the factor used
    (None: unchanged). Measured maps sit far inside (0.55-0.61)."""
    idx = {j: i for i, j in enumerate(sorted(doc["knots"]))}
    Lm, Hm = np.zeros((len(idx), len(idx))), np.zeros((len(idx), len(idx)))
    for part, M in ((doc["lin"], Lm), (doc["hinge"], Hm)):
        for j, row in part.items():
            for p, w in row.items():
                M[idx[j], idx[p]] = w
    rho = coupling_of(Lm, Hm)
    if rho < limit:
        return doc, None
    f = 0.95 * limit / rho
    scaled = {name: {j: {p: (w if p == j else w * f) for p, w in row.items()} for j, row in doc[name].items()}
              for name in ("lin", "hinge")}
    return {**doc, **scaled}, f


def ranges_at_stops(doc: dict) -> dict:
    """Each joint's angles at its motor's stops (shares 0 and 1) with every other joint at rest:
    what a range end means through the map (hardstops notes them as `map_ends`)."""
    from orca_core.joint_map import JointMap
    m = JointMap.from_doc(doc)
    out = {}
    for i, j in enumerate(m.joints):
        s = m.knots.copy()
        s[i] = 0.0
        lo = float(m.angles(s)[i])
        s[i] = 1.0
        out[j] = [round(lo, 1), round(float(m.angles(s)[i]), 1)]
    return out


def _trimmed_ridge(X: np.ndarray, y: np.ndarray, lam: float, free_from: int):
    """Least squares with hardstops' trimming (3 passes, TRIM_DEG or 3 robust sigma) and a ridge
    `lam` on the columns from `free_from` on (toward 0)."""
    keep = np.ones(len(y), bool)
    nr = X.shape[1] - free_from
    R = np.zeros((nr, X.shape[1]))
    R[np.arange(nr), free_from + np.arange(nr)] = np.sqrt(lam)
    p = np.zeros(X.shape[1])
    for _ in range(3):
        A = np.vstack([X[keep], R]) if nr and lam > 0 else X[keep]
        b = np.concatenate([y[keep], np.zeros(nr)]) if nr and lam > 0 else y[keep]
        p, *_ = np.linalg.lstsq(A, b, rcond=None)
        res = y - X @ p
        mad = 1.4826 * np.median(np.abs(res[keep] - np.median(res[keep])))
        keep = np.abs(res) <= max(hardstops.TRIM_DEG, 3 * mad)
    return p, keep


def with_board_rows(doc: dict, L, joints) -> dict | None:
    """`doc` with the rows of `joints` (kept on the board's range) the board's straight lines; None
    when that leaves no joint of its own (then the board's ranges are all there is). A joint map in
    force on the board before is not carried over for a kept joint: its rows bend at the rest points
    of the ranges it was measured with, so the kept joint gets the board range's straight line."""
    if doc is None:
        return None
    joints = set(joints)
    if set(doc["knots"]) <= joints:
        return None
    out = {**doc, "offsets": dict(doc["offsets"]), "lin": {j: dict(v) for j, v in doc["lin"].items()},
           "hinge": {j: dict(v) for j, v in doc["hinge"].items()}}
    for j in joints & set(doc["knots"]):
        lo, hi = L.rom[j]
        out["offsets"][j], slope = _line_row(float(lo), float(hi), doc["knots"][j])
        out["lin"][j] = {j: slope}
        out["hinge"].pop(j, None)
    return out


class MapModel:
    """A run's joint map as a predictor of rows (scoring: `joint_of_row`)."""

    def __init__(self, run: str, doc: dict):
        from orca_core.joint_map import JointMap
        self.L = hardstops.LinearMap(hardstops.STUDY / f"calib_{run}")
        self.map = JointMap.from_doc(doc)
        self._cache: dict = {}

    def angles(self, r: dict) -> dict:
        key = id(r)
        if key not in self._cache:
            self._cache[key] = (r, self.map.angles_of(shares(self.L, r)))
        return self._cache[key][1]

    def joint_of_row(self, j: str, r: dict) -> float:
        if not self.L.calibrated(j):
            raise ValueError(f"{j} is not calibrated in this run")
        q = self.angles(r)
        if j in q:
            return q[j]
        return hardstops.Linear.joint(self._linear(), j, r["motor"][j])

    def _linear(self):
        lin = hardstops.Linear.__new__(hardstops.Linear)
        lin.L, lin.rom = self.L, self.L.rom
        return lin
