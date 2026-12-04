"""Focus, tuned per camera during the full rig calibration only (decided 26 Nov), with the tower
in view and the camera identified (rig_cameras.preflight). The value goes into force with that
calibration's save (rig.yaml, rig_config.save_rig_local_uvc); every later preflight, still and hand
run locks it; the quick rig check and the hand run never tune.

- focus: absolute_focus swept coarse (FOCUS_COARSE) then fine around the best, always coming from
  below (the lens has hysteresis, uvc.FOCUS_APPROACH), for the tiles sharpest together: each tile's
  variance of the Laplacian over its pattern (found once, before the sweep: the tower does not
  move) placed in its own range over the sweep, the worst tile's place maximised (_balanced).
  Only values the camera holds are tried or returned (_holdable: multiples of FOCUS_STEP, as the
  camera's driver keeps them; uvcvideo rounds a BRIO's focus to 5s, so 44 was written to rig.yaml
  while the camera sat at 45). The current focus (config.yaml / rig.yaml) stays unless the tuned one
  is clearly sharper: both looked at again back to back (CORNER_FRAMES frames each), the tuned one
  kept only if its balanced score beats the current one's by FOCUS_KEEP_MARGIN and it finds at
  least as many tile corners (3 Dec: re-tuned on every calibration, camera a went 56, 52, 48, 44,
  48 within days, twice within minutes, each move a new basis for the lens model, for noise);
- exposure: not tuned (decided 28 Nov). absolute_exposure_time is the rig design's, config.yaml's
  (300, 30 ms, chosen 26 Nov for the hand photos), as the preflight locked it; rig.yaml never holds
  one (rig_config.RIG_FIXED_UVC). Tuned on the tower's white tiles it came out at 100 (10 ms) and
  left the hand photos half as bright (mean 72/255 against 152). Gain stays as config.yaml has it (0).

Bounded: ~16 focus settings, ~15 s a camera (each uvcc call ~0.7 s).
"""
from __future__ import annotations

import time
from collections.abc import Callable, Mapping

import numpy as np

from visual_calibration.uvc import FOCUS_APPROACH

FOCUS_COARSE = tuple(range(0, 121, 20))     # 0 far .. 255 near; the rig's cameras sit at 21..70
FOCUS_FINE = (-10, -5, 0, 5, 10)            # around the coarse best
FOCUS_RANGE = (0, 255)
FOCUS_STEP = 5                              # a BRIO's focus step (uvcvideo rounds to it): the only values tried
FOCUS_KEEP_MARGIN = 0.1                     # the tuned focus replaces the current one only if the worst
                                            # tile gains this much of its blurry-to-sharp range (_balanced)
FOCUS_FLAT = 0.2                            # a tile's sharpness range is taken as at least this of its sharpest
SETTLE_S = 0.4                              # a control set this long ago shows in the frames
CORNER_FRAMES = 3                           # frames per focus compared on corners: the fewest counts
MIN_CORNERS = 12                            # as the preflight's tile check


class TuneError(RuntimeError):
    """The camera cannot be tuned now (the tower not in view)."""


def _gray(img: np.ndarray) -> np.ndarray:
    import cv2
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def tile_masks(shape: tuple[int, ...], detections, obj) -> list[np.ndarray]:
    """Each found tile's pattern (its squares, from the corners found), one mask a tile."""
    import cv2
    sp = obj.spec
    lo, (w, h) = sp.margin, (sp.squares[0] * sp.square_size, sp.squares[1] * sp.square_size)
    region = np.array([[[lo, lo], [lo + w, lo], [lo + w, lo + h], [lo, lo + h]]], float)
    out = []
    for d in detections:
        if len(d.ids) < 4:
            continue
        H, _ = cv2.findHomography(sp.corners[d.ids][:, :2], d.uv)
        if H is not None:
            mask = np.zeros(shape[:2], np.uint8)
            cv2.fillPoly(mask, [cv2.perspectiveTransform(region, H)[0].astype(np.int32)], 1)
            out.append(mask.astype(bool))
    return out


def tile_mask(shape: tuple[int, ...], detections, obj) -> np.ndarray:
    """The pixels of every found tile's pattern."""
    return np.logical_or.reduce([np.zeros(shape[:2], bool), *tile_masks(shape, detections, obj)])


def sharpness(gray: np.ndarray, mask: np.ndarray) -> float:
    """The variance of the Laplacian over the mask: higher is sharper."""
    import cv2
    return float(cv2.Laplacian(gray, cv2.CV_64F)[mask].var())


def _corners(detections) -> int:
    return int(sum(len(d.ids) for d in detections))


def _scorer(tiles: Mapping[int, list[float]]) -> Callable[[list[float]], float]:
    """A score for one look at the tiles' sharpness, in the sweep's ranges (_balanced)."""
    a = np.array(list(tiles.values()), float)
    hi = a.max(axis=0)
    span = np.maximum(np.maximum(hi - a.min(axis=0), FOCUS_FLAT * hi), 1e-9)
    return lambda s: float(np.min(1.0 - (hi - np.array(s, float)) / span))


def _balanced(tiles: Mapping[int, list[float]]) -> dict[int, float]:
    """Each focus value's score from its tiles' sharpness: how far up its own range (blurriest to
    sharpest over the sweep) each tile is, the least of them. One number over every tile would go by
    the near tiles (bigger and finer in the image); a tile's range is at least FOCUS_FLAT of its
    sharpest, so a tile the focus hardly changes scores ~1 throughout, not its noise. The minimum,
    not the median: with 3 to 5 tiles in view the median gives up the worst-focused tile, and that
    is the one whose corners go."""
    score = _scorer(tiles)
    return {v: score(s) for v, s in tiles.items()}


def _holdable(controls) -> Callable[[int], int]:
    """value -> the focus the camera holds for it: in FOCUS_RANGE, on a FOCUS_STEP, then as the
    camera's driver keeps it (uvc.held: V4L2 rounds to the camera's own step; uvcc keeps it as it is,
    and a BRIO reads 52 back as 52 there, so a 5 keeps a rig's focus the same on a Mac and a Pi)."""
    from visual_calibration.uvc import held
    seen: dict[int, int] = {}

    def hold(v) -> int:
        v = min(max(int(round(float(v) / FOCUS_STEP)) * FOCUS_STEP, FOCUS_RANGE[0]), FOCUS_RANGE[1])
        if v not in seen:
            seen[v] = int(held(controls, {"absolute_focus": v})["absolute_focus"])
        return seen[v]
    return hold


def tune_focus(set_focus: Callable[[int], None], grab: Callable[[float], np.ndarray], masks: list[np.ndarray],
               check: Callable[[], None] | None = None, coarse=FOCUS_COARSE, fine=FOCUS_FINE,
               hold: Callable[[int], int] | None = None) -> dict:
    """The absolute_focus that sharpens every tile best (_balanced): {best, scores {value: score},
    tiles {value: [each tile's sharpness]}}; each value approached from below. `hold`: value -> the
    value the camera holds (_holdable); only those are tried, so only one of them is the best."""
    tiles: dict[int, list[float]] = {}
    hold = hold or (lambda v: min(max(int(v), FOCUS_RANGE[0]), FOCUS_RANGE[1]))

    def score(values) -> None:
        values = sorted({hold(v) for v in values} - set(tiles))
        if values:
            set_focus(max(FOCUS_RANGE[0], values[0] - FOCUS_APPROACH))
        for v in values:
            if check:
                check()
            set_focus(v)
            gray = _gray(grab(time.monotonic() + SETTLE_S))
            tiles[v] = [sharpness(gray, m) for m in masks]

    score(coarse)
    scores = _balanced(tiles)
    score(max(scores, key=scores.get) + k for k in fine)
    scores = _balanced(tiles)
    return {"best": max(scores, key=scores.get), "scores": {k: round(v, 3) for k, v in sorted(scores.items())},
            "tiles": {k: [round(x, 1) for x in v] for k, v in sorted(tiles.items())}}


def _approach(set_focus: Callable[[int], None], value: int) -> None:
    """Focus `value`, coming from below (the lens' hysteresis)."""
    set_focus(max(FOCUS_RANGE[0], value - FOCUS_APPROACH))
    set_focus(value)


def _look_at(set_focus: Callable[[int], None], grab: Callable[[float], np.ndarray], detector,
             masks: list[np.ndarray], value: int, frames: int = CORNER_FRAMES) -> tuple[int, list[float]]:
    """Focus `value` (approached from below) over `frames` frames: the fewest tile corners found,
    and each tile's median sharpness."""
    _approach(set_focus, value)
    after, counts, sharp = time.monotonic() + SETTLE_S, [], []
    for _ in range(frames):
        img = grab(after)
        counts.append(_corners(detector.detect(img)))
        gray = _gray(img)
        sharp.append([sharpness(gray, m) for m in masks])
        after = time.monotonic()
    return min(counts), [float(x) for x in np.median(np.array(sharp, float), axis=0)]


def tune(controls, grab: Callable[[float], np.ndarray], detector, uvc: Mapping,
         check: Callable[[], None] | None = None) -> dict:
    """One camera's focus, set through `controls` (uvc.Uvcc: set(control, value)), frames from
    `grab(after)` (a frame captured after that monotonic time), at the exposure the preflight
    locked (`uvc`'s, the rig design's: never set here). Leaves the camera at the tuned focus.
    {absolute_focus, absolute_exposure_time (`uvc`'s), focus, exposure {fixed: True, ok, why, value},
    was, seconds}."""
    t0 = time.monotonic()
    first = grab(time.monotonic())
    dets = detector.detect(first)
    if _corners(dets) < MIN_CORNERS:
        raise TuneError(f"sees {_corners(dets)} tile corners: the tower on the plate, in view?")

    def set_focus(v: int) -> None:
        controls.set("absolute_focus", v)

    masks = tile_masks(first.shape, dets, detector.obj)
    if not masks:   # corners enough, but no tile's pattern could be placed: nothing to score the focus on
        raise TuneError(f"sees {_corners(dets)} tile corners but no tile's pattern could be placed from them: "
                        "the tower squarely in view, not at the edge of the image?")
    hold = _holdable(controls)
    swept = tune_focus(set_focus, grab, masks, check, hold=hold)
    focus = {**swept, "ok": True, "why": None, "kept": None}
    was, at = uvc.get("absolute_focus"), None
    current = None if was is None else hold(was)              # as the camera holds it (rig.yaml's 44 is 45)
    if current is not None and current != focus["best"]:      # the current focus stays unless clearly beaten
        if check:
            check()
        score = _scorer({int(k): v for k, v in swept["tiles"].items()})
        config, config_sharp = _look_at(set_focus, grab, detector, masks, current)
        at = focus["best"]
        tuned, tuned_sharp = _look_at(set_focus, grab, detector, masks, at)
        focus["corners"] = {"config": config, "tuned": tuned}
        focus["compared"] = {"config": round(score(config_sharp), 3), "tuned": round(score(tuned_sharp), 3),
                             "margin": FOCUS_KEEP_MARGIN}
        gain = focus["compared"]["tuned"] - focus["compared"]["config"]
        if tuned < config:
            focus.update(ok=False, best=current, why=f"focus {at} found {tuned} tile corners, config.yaml's {current} "
                                                     f"{config}: kept {current}")
        elif gain < FOCUS_KEEP_MARGIN:
            focus.update(best=current, kept=f"focus {at} is not clearly sharper than the current {current} "
                                            f"(score {gain:+.3f}, needs +{FOCUS_KEEP_MARGIN}): kept {current}")
    if at != focus["best"]:
        _approach(set_focus, focus["best"])
    value = uvc.get("absolute_exposure_time")
    exposure = {"fixed": True, "ok": True, "why": None, "value": None if value is None else int(value)}
    return {"absolute_focus": focus["best"], "absolute_exposure_time": exposure["value"], "focus": focus,
            "exposure": exposure, "was": {"absolute_focus": was}, "seconds": round(time.monotonic() - t0, 1)}
