"""Focus and exposure, tuned per camera during the full rig calibration only (decided 26 Nov), with
the tower in view and the camera identified (rig_cameras.preflight). The values go into force with
that calibration's save (rig.yaml, rig_config.save_rig_local_uvc); every later preflight, still and
hand run locks them; the quick rig check and the hand run never tune.

- focus: absolute_focus swept coarse (FOCUS_COARSE) then fine around the best, always coming from
  below (the lens has hysteresis, uvc.FOCUS_APPROACH), for the sharpest tiles: the variance of the
  Laplacian over the tiles' pattern (found once, before the sweep: the tower does not move);
- exposure: absolute_exposure_time among the flicker-safe values (multiples of half the mains
  period: 10 ms at 50 Hz, the camera's power_line_frequency) up to one frame (EXPOSURE_MAX): the one
  that finds the most tile corners, about the same count in every frame (STABLE_CORNERS), with at
  most MAX_CLIPPED of the tile pixels clipped; ties: the brightest tile whites. None steady: the
  most corners among the unclipped; every one clipped: config.yaml's exposure kept. Gain stays as
  config.yaml has it (0).

Bounded: ~13 focus and 3 exposure settings, ~20 s a camera (each uvcc call ~0.7 s).
"""
from __future__ import annotations

import time
from collections.abc import Callable, Mapping

import numpy as np

from visual_calibration.uvc import CLIP_LEVEL, FOCUS_APPROACH

FOCUS_COARSE = tuple(range(0, 121, 20))     # 0 far .. 255 near; the rig's cameras sit at 21..70
FOCUS_FINE = (-8, -4, 0, 4, 8)              # around the coarse best
FOCUS_RANGE = (0, 255)
SETTLE_S = 0.4                              # a control set this long ago shows in the frames
EXPOSURE_FRAMES = 3                         # frames per exposure: the corner count must hold in each
EXPOSURE_MAX = 333                          # 100 µs units: one frame at 30 fps
MAX_CLIPPED = 0.01                          # share of tile pixels at CLIP_LEVEL (as uvc.compare)
STABLE_CORNERS, STABLE_SHARE = 2, 0.01      # an exposure's frames agree within this many corners (or share)
WHITE_PERCENTILE = 95                       # "the tile whites": this percentile of the tile pixels
MIN_CORNERS = 12                            # as the preflight's tile check


class TuneError(RuntimeError):
    """The camera cannot be tuned now (the tower not in view)."""


def _gray(img: np.ndarray) -> np.ndarray:
    import cv2
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def tile_mask(shape: tuple[int, ...], detections, obj) -> np.ndarray:
    """The pixels of every found tile's pattern (its squares, from the corners found)."""
    import cv2
    sp = obj.spec
    lo, (w, h) = sp.margin, (sp.squares[0] * sp.square_size, sp.squares[1] * sp.square_size)
    region = np.array([[[lo, lo], [lo + w, lo], [lo + w, lo + h], [lo, lo + h]]], float)
    mask = np.zeros(shape[:2], np.uint8)
    for d in detections:
        if len(d.ids) < 4:
            continue
        H, _ = cv2.findHomography(sp.corners[d.ids][:, :2], d.uv)
        if H is not None:
            cv2.fillPoly(mask, [cv2.perspectiveTransform(region, H)[0].astype(np.int32)], 1)
    return mask.astype(bool)


def sharpness(gray: np.ndarray, mask: np.ndarray) -> float:
    """The variance of the Laplacian over the mask: higher is sharper."""
    import cv2
    return float(cv2.Laplacian(gray, cv2.CV_64F)[mask].var())


def exposure_candidates(power_line_frequency: int | None, longest: int = EXPOSURE_MAX) -> list[int]:
    """Flicker-safe exposures (100 µs units): multiples of half the mains period (UVC 1 = 50 Hz,
    2 = 60 Hz; anything else is taken as 50 Hz) up to `longest`."""
    half = 10000.0 / (2 * (60 if power_line_frequency == 2 else 50))
    return [int(round(k * half)) for k in range(1, int((longest + 0.5) // half) + 1)]


def _corners(detections) -> int:
    return int(sum(len(d.ids) for d in detections))


def tune_focus(set_focus: Callable[[int], None], grab: Callable[[float], np.ndarray], mask: np.ndarray,
               check: Callable[[], None] | None = None, coarse=FOCUS_COARSE, fine=FOCUS_FINE) -> dict:
    """The sharpest absolute_focus: {best, scores {value: sharpness}}; each value approached from below."""
    scores: dict[int, float] = {}

    def score(values) -> None:
        values = sorted({min(max(int(v), FOCUS_RANGE[0]), FOCUS_RANGE[1]) for v in values} - set(scores))
        if values:
            set_focus(max(FOCUS_RANGE[0], values[0] - FOCUS_APPROACH))
        for v in values:
            if check:
                check()
            set_focus(v)
            scores[v] = sharpness(_gray(grab(time.monotonic() + SETTLE_S)), mask)

    score(coarse)
    best = max(scores, key=scores.get)
    score(best + k for k in fine)
    best = max(scores, key=scores.get)
    return {"best": best, "scores": {k: round(v, 1) for k, v in sorted(scores.items())}}


def _stable(counts: list[int]) -> bool:
    """The corner counts of one exposure's frames hold: within STABLE_CORNERS (or STABLE_SHARE of the
    most) of each other; a corner or two found in one frame and not the next is the detector's jitter."""
    return max(counts) - min(counts) <= max(STABLE_CORNERS, STABLE_SHARE * max(counts))


def tune_exposure(set_exposure: Callable[[int], None], grab: Callable[[float], np.ndarray], detector,
                  candidates, check: Callable[[], None] | None = None, frames: int = EXPOSURE_FRAMES,
                  keep: int | None = None) -> dict:
    """The exposure with the most corners, found in every one of `frames` frames (_stable), tile
    whites not clipped: {best, ok, why, tried {value: {corners, stable, white, clipped}}}. None
    stable: the most corners among the unclipped; none unclipped either: `keep` (the config's)."""
    tried: dict[int, dict] = {}
    for v in candidates:
        if check:
            check()
        set_exposure(int(v))
        after, counts, whites, clipped = time.monotonic() + SETTLE_S, [], [], []
        for _ in range(frames):
            img = grab(after)
            after = time.monotonic()
            gray = _gray(img)
            dets = detector.detect(img)
            counts.append(_corners(dets))
            px = gray[tile_mask(gray.shape, dets, detector.obj)]
            whites.append(float(np.percentile(px, WHITE_PERCENTILE)) if px.size else 0.0)
            clipped.append(float((px >= CLIP_LEVEL).mean()) if px.size else 0.0)
        tried[int(v)] = {"corners": counts, "stable": _stable(counts), "white": round(float(np.mean(whites)), 1),
                         "clipped": round(max(clipped), 4)}
    unclipped = [v for v, t in tried.items() if t["clipped"] <= MAX_CLIPPED and min(t["corners"]) > 0]
    good = [v for v in unclipped if tried[v]["stable"]]
    pool = good or unclipped
    if pool:
        best = max(pool, key=lambda v: (min(tried[v]["corners"]), tried[v]["white"]))
    else:
        best = keep if keep is not None else min(tried, key=lambda v: (tried[v]["clipped"], -min(tried[v]["corners"])))
    why = (None if good else
           f"no exposure kept its corners from frame to frame: kept {best} (the most corners, the tile whites "
           "unclipped)" if pool else
           f"every exposure clipped the tile whites (over {MAX_CLIPPED:.0%}) or found no corner: kept "
           + (f"config.yaml's {best}" if keep is not None else f"{best} (the least clipped)"))
    return {"best": int(best), "ok": bool(good), "why": why, "tried": tried}


def tune(controls, grab: Callable[[float], np.ndarray], detector, uvc: Mapping,
         check: Callable[[], None] | None = None) -> dict:
    """One camera: focus, then exposure, set through `controls` (uvc.Uvcc: set(control, value)),
    frames from `grab(after)` (a frame captured after that monotonic time). Leaves the camera at
    the tuned values. {absolute_focus, absolute_exposure_time, focus, exposure, seconds}."""
    t0 = time.monotonic()
    first = grab(time.monotonic())
    dets = detector.detect(first)
    if _corners(dets) < MIN_CORNERS:
        raise TuneError(f"sees {_corners(dets)} tile corners: the tower on the plate, in view?")
    mask = tile_mask(first.shape, dets, detector.obj)
    focus = tune_focus(lambda v: controls.set("absolute_focus", v), grab, mask, check)
    controls.set("absolute_focus", max(FOCUS_RANGE[0], focus["best"] - FOCUS_APPROACH))
    controls.set("absolute_focus", focus["best"])
    exposure = tune_exposure(lambda v: controls.set("absolute_exposure_time", v), grab, detector,
                             exposure_candidates(uvc.get("power_line_frequency")), check,
                             keep=uvc.get("absolute_exposure_time"))
    controls.set("absolute_exposure_time", exposure["best"])
    return {"absolute_focus": focus["best"], "absolute_exposure_time": exposure["best"], "focus": focus,
            "exposure": exposure, "was": {k: uvc.get(k) for k in ("absolute_focus", "absolute_exposure_time")},
            "seconds": round(time.monotonic() - t0, 1)}
