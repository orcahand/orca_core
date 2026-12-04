# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""A hand's measured joint map: motor positions to joint angles and back, with
the joints' coupling.

The linear map turns each joint's motor position into its angle on its own,
along a straight line between the joint's range ends. On a tendon hand a joint
also moves when another joint's motor moves (a PIP motor pulls its MCP, the
wrist drags the fingers), and a flexor bends a little differently either side
of its rest point. The coupled hinge map measured on the camera rig adds both:

    q_j = offset_j + sum_p lin_jp * (s_p - k_p) + sum_p hinge_jp * min(s_p - k_p, 0)

``s_p`` is joint ``p``'s motor share: 0 at its calibrated low motor stop and 1
at the high one, oriented like the joint (an inverted joint's share runs
backwards), so ``s`` only depends on the motor calibration. ``k_p`` is the share
of the joint's rest pose, where its hinge bends. ``lin_jj`` and ``hinge_jj``
are the joint's own slope (degrees per share; above and below its rest point it
is ``lin_jj`` and ``lin_jj + hinge_jj``), the rest are its coupling to other
joints' motors. A joint with no terms besides its own ``lin`` is linear.

Sensing is two small matrix products. Commanding inverts the map with Newton
steps on its pieces: within one combination of hinge sides the map is linear,
so a step lands exactly, and two or three steps settle the side each joint is
on. Joints not commanded hold their motor share (:meth:`JointMap.motor_shares`
takes them), so a command naming one finger moves only its motors; a command
that names a joint at its present angle (an interpolated move holds every joint
it is given) moves that joint's motor as far as the coupling needs to keep the
angle. Commanded shares stay within the motors' calibrated travel: a target
the map cannot reach there (the other joints where they are) is met as nearly
as the travel allows. Every map is checked to be invertible
(:data:`MAX_COUPLING`).

In ``joint_ranges.yaml`` (and in section 18 of the board's store) the map sits
beside the joint ranges it was measured with, as::

    joint_map:
      format: 1
      kind: coupled-hinge
      shape: map-best-20261201          # the shared coupling shape it was fitted with
      knots:   {joint: k, ...}           # rest share per joint
      offsets: {joint: deg, ...}         # angle at the rest point (all shares at their knots)
      lin:     {joint: {partner: deg per share, ...}, ...}
      hinge:   {joint: {partner: deg per share, ...}, ...}

A reader that does not know it uses the joint ranges' straight lines, which
stay the best straight-line fit of the same measurement.
"""

from __future__ import annotations

import logging
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence

import numpy as np

logger = logging.getLogger(__name__)

FORMAT = 1
KIND = "coupled-hinge"
KEY = "joint_map"

_EPS = 1e-12

# Newton on the pieces: exact within one combination of hinge sides, so it
# settles in a few steps; a residual still above TOL_DEG after MAX_STEPS is a
# map that cannot reach the target (reported, the best step is used).
MAX_STEPS = 12
TOL_DEG = 1e-6

# A joint's own slope must stay at least this (degrees per share of its motor
# travel) on both sides of its rest point: a flatter joint cannot be commanded.
MIN_OWN_SLOPE = 5.0

# Invertibility, checked for every map: with D the joints' own slopes (the smaller of the two
# sides of rest) and C their coupling (per term the larger magnitude of its two sides), the
# spectral radius of D^-1 C must stay below this. Then the map's Jacobian on every piece, and
# every principal block of it (some joints held), is an H-matrix with a positive diagonal, hence a
# P-matrix: the map is one-to-one, and commanding any subset of joints within bounds has one
# answer. Measured maps sit at 0.55-0.61 (13 runs, 3 hands).
MAX_COUPLING = 0.9


class JointMapError(ValueError):
    """A joint map document that cannot be used."""


def _finite(value: Any) -> bool:
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(float(value)))


class JointMap:
    """One hand's coupled hinge map over ``joints`` (the joints it holds a row for).

    Build it with :meth:`from_doc`; ``doc`` gives it back. Shares and angles are
    numpy arrays over :attr:`joints` in that order.
    """

    def __init__(self, joints: Sequence[str], knots: np.ndarray, offsets: np.ndarray,
                 lin: np.ndarray, hinge: np.ndarray, shape: Optional[str] = None):
        self.joints: List[str] = [str(j) for j in joints]
        self.index: Dict[str, int] = {j: i for i, j in enumerate(self.joints)}
        self.knots = np.asarray(knots, dtype=np.float64)
        self.offsets = np.asarray(offsets, dtype=np.float64)
        self.lin = np.asarray(lin, dtype=np.float64)
        self.hinge = np.asarray(hinge, dtype=np.float64)
        self.shape = shape
        n = len(self.joints)
        if self.knots.shape != (n,) or self.offsets.shape != (n,) \
                or self.lin.shape != (n, n) or self.hinge.shape != (n, n):
            raise JointMapError("knots, offsets and the term matrices do not match the joints")
        for name, arr in (("knots", self.knots), ("offsets", self.offsets),
                          ("lin", self.lin), ("hinge", self.hinge)):
            if not np.all(np.isfinite(arr)):
                raise JointMapError(f"the map's {name} hold a value that is not a finite number")
        own_hi = np.diag(self.lin)
        own_lo = own_hi + np.diag(self.hinge)
        flat = [j for j, a, b in zip(self.joints, own_hi, own_lo) if min(a, b) < MIN_OWN_SLOPE]
        if flat:
            raise JointMapError(
                f"{', '.join(flat)}: own slope below {MIN_OWN_SLOPE:g} degrees per share of the motor "
                "travel on one side of the rest point; such a joint cannot be commanded")
        rho = self.coupling()
        if not rho < MAX_COUPLING:
            raise JointMapError(
                f"its coupling is too strong to invert safely (spectral radius {rho:.2f} of the coupling "
                f"over the own slopes, at most {MAX_COUPLING:g}): commanding it could have no or several answers")

    # ------------------------------------------------------------ documents
    @classmethod
    def from_doc(cls, doc: Mapping[str, Any], joint_ids: Optional[Iterable[str]] = None) -> "JointMap":
        """The map a ``joint_map`` document describes.

        ``joint_ids`` (default: any) are the joints of the hand it is for; a row
        or a term naming another joint is an error, not ignored: a map is fitted
        as a whole.

        Raises:
            JointMapError: not a map this orca_core reads, or not a usable one.
        """
        if not isinstance(doc, Mapping):
            raise JointMapError(f"a joint map is a mapping, got {type(doc).__name__}")
        fmt = doc.get("format")
        if fmt != FORMAT:
            raise JointMapError(f"joint map format {fmt!r}; this orca_core reads format {FORMAT}")
        if doc.get("kind") != KIND:
            raise JointMapError(f"joint map kind {doc.get('kind')!r}; this orca_core reads {KIND!r}")
        knots, offsets = doc.get("knots"), doc.get("offsets")
        lin, hinge = doc.get("lin") or {}, doc.get("hinge") or {}
        for name, part in (("knots", knots), ("offsets", offsets), ("lin", lin), ("hinge", hinge)):
            if not isinstance(part, Mapping):
                raise JointMapError(f"the joint map's {name} is not a mapping")
        joints = sorted(map(str, knots))
        if not joints:
            raise JointMapError("the joint map holds no joint")
        if set(map(str, offsets)) != set(joints) or not set(map(str, lin)) <= set(joints) \
                or not set(map(str, hinge)) <= set(joints):
            raise JointMapError("the joint map's knots, offsets and terms name different joints")
        if joint_ids is not None:
            unknown = sorted(set(joints) - set(map(str, joint_ids)))
            if unknown:
                raise JointMapError(f"the joint map names {', '.join(unknown)}, not joints of this hand")
        index = {j: i for i, j in enumerate(joints)}
        n = len(joints)
        K, C = np.zeros(n), np.zeros(n)
        L, H = np.zeros((n, n)), np.zeros((n, n))
        for j in joints:
            k, c = knots[j], offsets[j]
            if not (_finite(k) and _finite(c)):
                raise JointMapError(f"{j}: its knot and offset must be finite numbers")
            K[index[j]], C[index[j]] = float(k), float(c)
        for name, part, M in (("lin", lin, L), ("hinge", hinge, H)):
            for j, row in part.items():
                if not isinstance(row, Mapping):
                    raise JointMapError(f"{name} terms of {j} are not a mapping")
                for p, w in row.items():
                    if str(p) not in index:
                        raise JointMapError(f"{name} term of {j} names {p!r}, which has no row in the map")
                    if not _finite(w):
                        raise JointMapError(f"{name} term {j} <- {p} is not a finite number")
                    M[index[str(j)], index[str(p)]] = float(w)
        return cls(joints, K, C, L, H, shape=str(doc["shape"]) if doc.get("shape") else None)

    def coupling(self) -> float:
        """The invertibility margin (:data:`MAX_COUPLING`): spectral radius of the joints' worst-case
        coupling over their smallest own slopes, across every piece of the map."""
        return coupling_of(self.lin, self.hinge)

    @property
    def doc(self) -> Dict[str, Any]:
        """The ``joint_map`` document (plain floats, zero terms left out)."""
        def terms(M):
            out = {}
            for i, j in enumerate(self.joints):
                row = {p: float(M[i, q]) for q, p in enumerate(self.joints) if M[i, q] != 0.0}
                if row:
                    out[j] = row
            return out
        doc: Dict[str, Any] = {"format": FORMAT, "kind": KIND}
        if self.shape:
            doc["shape"] = self.shape
        doc.update({
            "knots": {j: float(k) for j, k in zip(self.joints, self.knots)},
            "offsets": {j: float(c) for j, c in zip(self.joints, self.offsets)},
            "lin": terms(self.lin),
            "hinge": terms(self.hinge),
        })
        return doc

    @classmethod
    def linear(cls, roms: Mapping[str, Sequence[float]], knots: Optional[Mapping[str, float]] = None
               ) -> "JointMap":
        """The straight-line map of ``roms`` (joint -> ``[lo, hi]`` at shares 0 and 1)."""
        joints = sorted(roms)
        n = len(joints)
        K = np.array([float((knots or {}).get(j, 0.5)) for j in joints])
        span = np.array([float(roms[j][1]) - float(roms[j][0]) for j in joints])
        C = np.array([float(roms[j][0]) for j in joints]) + K * span
        return cls(joints, K, C, np.diag(span), np.zeros((n, n)))

    # ------------------------------------------------------------ evaluation
    def angles(self, shares: np.ndarray) -> np.ndarray:
        """Joint angles (degrees) of motor shares, both over :attr:`joints`;
        ``shares`` may be a batch (rows)."""
        x = np.asarray(shares, dtype=np.float64) - self.knots
        return self.offsets + x @ self.lin.T + np.minimum(x, 0.0) @ self.hinge.T

    def jacobian(self, shares: np.ndarray) -> np.ndarray:
        """d angle / d share at ``shares`` (the piece they are on)."""
        below = np.asarray(shares, dtype=np.float64) < self.knots
        return self.lin + self.hinge * below[None, :]

    def shares(self, targets: np.ndarray, start: Optional[np.ndarray] = None,
               free: Optional[np.ndarray] = None, lower: Optional[np.ndarray] = None,
               upper: Optional[np.ndarray] = None) -> "Solution":
        """Motor shares that give the angles ``targets`` (over :attr:`joints`)
        for the joints ``free`` (a bool mask; default all), the others held at
        ``start`` (default: their knots).

        ``lower``/``upper`` bound each free share (default unbounded). The answer
        is the box-constrained one: every free joint either reaches its target
        inside its bounds, or sits on the bound its target lies beyond (its angle
        there short of the target, pushing outward). With the coupling inside
        :data:`MAX_COUPLING` that answer is unique and moves continuously with
        the targets. Found by an active set on Newton solves (a joint is held on a
        bound it would cross, and let go again once its target lies inside), checked
        against those conditions, and by projected Jacobi steps (a contraction
        here) should the active set not settle."""
        s = (self.knots.copy() if start is None else np.array(start, dtype=np.float64))
        targets = np.asarray(targets, dtype=np.float64)
        n = len(self.joints)
        commanded = np.ones(n, bool) if free is None else np.array(free, bool)
        lo = np.full(n, -np.inf) if lower is None else np.asarray(lower, dtype=np.float64)
        hi = np.full(n, np.inf) if upper is None else np.asarray(upper, dtype=np.float64)
        s[commanded] = np.clip(s[commanded], lo[commanded], hi[commanded])
        pinned = np.zeros(n, bool)
        steps, settled = 0, False
        for _ in range(4 * n + 4):
            sol = self._newton(targets, s, commanded & ~pinned)
            steps += sol.steps
            s = sol.shares
            out = commanded & ~pinned & ((s < lo - _EPS) | (s > hi + _EPS))
            if out.any():
                # Hold the one furthest out on its bound; solve the rest again.
                over = np.where(out, np.maximum(lo - s, s - hi), -np.inf)
                i = int(np.argmax(over))
                s[i] = lo[i] if s[i] < lo[i] else hi[i]
                pinned[i] = True
                continue
            r = targets - self.angles(s)
            inward = pinned & (((s >= hi - _EPS) & (r < -TOL_DEG)) | ((s <= lo + _EPS) & (r > TOL_DEG)))
            if inward.any():
                # Its target lies inside now: let go of the one that pulls most.
                i = int(np.argmax(np.where(inward, np.abs(r), -np.inf)))
                pinned[i] = False
                continue
            settled = sol.residual < 1e-6 or not (commanded & ~pinned).any()
            break
        if not settled:
            s = self._projected_jacobi(targets, s, commanded, lo, hi)
        r = (targets - self.angles(s))[commanded]
        return Solution(s, float(np.max(np.abs(r))) if r.size else 0.0, steps)

    def _projected_jacobi(self, targets, s, free, lo, hi, iters: int = 2000, tol: float = 1e-10):
        """The box-constrained answer by projected nonlinear Jacobi: each free joint set to where its
        own piecewise line meets its target with the others where they are, then held within its
        bounds. A contraction when the coupling is inside :data:`MAX_COUPLING`."""
        s = np.where(free, np.clip(s, lo, hi), s)
        own_hi, own_hinge = np.diag(self.lin), np.diag(self.hinge)
        for _ in range(iters):
            x = s - self.knots
            q = self.angles(s)
            own = own_hi * x + own_hinge * np.minimum(x, 0.0)
            want = targets - (q - own)                       # what the joint's own term must give
            xn = np.where(want >= 0.0, want / own_hi, want / (own_hi + own_hinge))
            new = np.where(free, np.clip(self.knots + xn, lo, hi), s)
            if np.max(np.abs(new - s)) < tol:
                return new
            s = new
        return s

    def _newton(self, targets: np.ndarray, start: np.ndarray, free: np.ndarray) -> "Solution":
        s = start.copy()
        idx = np.flatnonzero(free)
        best, best_err, steps = s.copy(), math.inf, 0
        for steps in range(MAX_STEPS + 1):
            x = s - self.knots
            r = (targets - (self.offsets + self.lin @ x + self.hinge @ np.minimum(x, 0.0)))[idx]
            err = float(np.max(np.abs(r))) if r.size else 0.0
            if err < best_err:
                best, best_err = s.copy(), err
            if err < TOL_DEG or steps == MAX_STEPS:
                break
            J = (self.lin + self.hinge * (x < 0.0)[None, :])[np.ix_(idx, idx)]
            try:
                s[idx] = s[idx] + np.linalg.solve(J, r)
            except np.linalg.LinAlgError:
                break
        return Solution(best, best_err, steps)

    # ------------------------------------------------------------ dict helpers
    def angles_of(self, shares: Mapping[str, Optional[float]]) -> Dict[str, float]:
        """Angles of the joints with a share in ``shares`` (joint -> share or
        ``None``); a joint without one (its motor not calibrated) is left out
        and moves no other joint (taken at its rest point)."""
        s = self.knots.copy()
        known = np.zeros(len(self.joints), bool)
        for j, v in shares.items():
            i = self.index.get(j)
            if i is not None and v is not None:
                s[i] = float(v)
                known[i] = True
        q = self.angles(s)
        return {j: float(q[i]) for i, j in enumerate(self.joints) if known[i]}

    def motor_shares(self, targets: Mapping[str, float], held: Mapping[str, Optional[float]],
                     bounds: Optional[Mapping[str, Sequence[float]]] = None) -> Dict[str, float]:
        """Shares that put the joints in ``targets`` (joint -> degrees) at their
        angles, every other joint's motor held at its share in ``held`` (its
        rest point where ``held`` has none). ``bounds`` (joint -> ``(lo, hi)``
        shares; default ``(0, 1)``, the calibrated travel) bound the commanded
        joints' shares (:meth:`shares`); a joint held there misses its target.
        A target that is not a finite number is not commanded. Returns the
        commanded joints' shares."""
        return self.reach(targets, held, bounds)[0]

    def reach(self, targets: Mapping[str, float], held: Mapping[str, Optional[float]],
              bounds: Optional[Mapping[str, Sequence[float]]] = None) -> tuple:
        """:meth:`motor_shares`, and the angles the commanded joints reach with them
        (their targets, or as near as their motors' travel allows): ``(shares, angles)``."""
        s = self.knots.copy()
        for j, v in held.items():
            i = self.index.get(j)
            if i is not None and v is not None and math.isfinite(v):
                s[i] = float(v)
        q = self.angles(s)
        n = len(self.joints)
        free = np.zeros(n, bool)
        lo, hi = np.zeros(n), np.ones(n)
        for j, v in targets.items():
            i = self.index.get(j)
            if i is None or v is None or not math.isfinite(float(v)):
                continue
            q[i] = float(v)
            free[i] = True
            if bounds is not None and j in bounds:
                lo[i], hi[i] = float(bounds[j][0]), float(bounds[j][1])
        if not free.any():
            return {}, {}
        sol = self.shares(q, start=s, free=free, lower=lo, upper=hi)
        if sol.residual > 1e-3:
            _warn_unreached(sol.residual)
        got = self.angles(sol.shares)
        return ({j: float(sol.shares[i]) for i, j in enumerate(self.joints) if free[i]},
                {j: float(got[i]) for i, j in enumerate(self.joints) if free[i]})

    def is_linear(self) -> bool:
        """True when the map has no coupling and no hinge: the joint ranges' straight lines."""
        return not np.any(self.hinge) and not np.any(self.lin - np.diag(np.diag(self.lin)))

    def __repr__(self) -> str:
        nz = int(np.count_nonzero(self.lin) + np.count_nonzero(self.hinge))
        return f"JointMap({len(self.joints)} joints, {nz} terms, shape={self.shape!r})"


_last_unreached_warning = [0.0]


def _warn_unreached(residual: float) -> None:
    """Say so at most every 5 s: the joint loop asks at its loop rate."""
    import time
    now = time.monotonic()
    if now - _last_unreached_warning[0] >= 5.0:
        _last_unreached_warning[0] = now
        logger.warning("the joint map cannot reach the commanded angles within the motors' travel "
                       "(off by up to %.3g degrees); the nearest reachable is commanded", residual)


class Solution:
    """What :meth:`JointMap.shares` found: the shares, the largest angle
    residual of the commanded joints (degrees), and the Newton steps taken."""

    __slots__ = ("shares", "residual", "steps")

    def __init__(self, shares: np.ndarray, residual: float, steps: int):
        self.shares, self.residual, self.steps = shares, residual, steps


def coupling_of(lin: np.ndarray, hinge: np.ndarray) -> float:
    """Spectral radius of D^-1 C for term matrices ``lin``, ``hinge`` (:data:`MAX_COUPLING`)."""
    own = np.minimum(np.diag(lin), np.diag(lin) + np.diag(hinge))
    if np.any(own <= 0):
        return math.inf
    off = np.maximum(np.abs(lin), np.abs(lin + hinge))
    np.fill_diagonal(off, 0.0)
    return float(np.max(np.abs(np.linalg.eigvals(off / own[:, None])))) if len(own) else 0.0


def from_ranges_doc(doc: Optional[Mapping[str, Any]], joint_ids: Iterable[str],
                    where: str = "the joint ranges") -> Optional[JointMap]:
    """The map in a joint-ranges document (``joint_ranges.yaml``'s mapping, or
    the board's section 16/18), or ``None`` when it holds none or one this
    orca_core cannot use (logged: the joint ranges' straight lines are used)."""
    raw = (doc or {}).get(KEY)
    if raw is None:
        return None
    try:
        return JointMap.from_doc(raw, joint_ids)
    except JointMapError as exc:
        logger.warning("the joint map in %s is not used (%s); the joint ranges' straight lines are", where, exc)
        return None
