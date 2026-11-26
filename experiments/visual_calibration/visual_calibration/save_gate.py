"""Whether a solve may be saved to the rig (decided 26 Nov): saving is always possible, except

- the overall fit (RMS over every corner) above FIT_BLOCK_PX: blocked; FIT_WARN_PX..FIT_BLOCK_PX: a warning;
- a camera's solved precision (the solve's `std` of its translation, rotation) worse than
  PRECISION_MM or PRECISION_DEG on any axis: blocked (1b only: 1a solves no camera pose);
- a camera far from its mount (rig.yaml over config.yaml; the solve's `camera_far`): a warning;
- single photos never block; those above RETAKE_PX are listed for a retake.

`gate(result, step)`: {verdict: ok | warn | block, fit_px, blocks, warnings, precision, retake, limits}.
"""
from __future__ import annotations

import math
from collections.abc import Mapping

FIT_WARN_PX = 1.0
FIT_BLOCK_PX = 1.6
PRECISION_MM = 0.5
PRECISION_DEG = 0.2
RETAKE_PX = 3.0
LIMITS = {"fit_warn_px": FIT_WARN_PX, "fit_block_px": FIT_BLOCK_PX, "precision_mm": PRECISION_MM,
          "precision_deg": PRECISION_DEG, "retake_px": RETAKE_PX}


def _worst(values) -> float:
    """The largest |value|; inf when there is none or one is not a number (precision unknown)."""
    v = [abs(float(x)) for x in (values or [])]
    return max(v) if v and all(math.isfinite(x) for x in v) else math.inf


def precision(result: Mapping) -> dict[str, dict]:
    """Each solved camera's precision from the solve's std: {camera: {mm, deg}} (worst axis). The
    top-level camera_translation / camera_rotation are the gauge camera's, "a"."""
    std = result.get("std") or {}
    out = {}
    if "camera_translation" in std:
        out["a"] = {"mm": _worst(std.get("camera_translation")), "deg": _worst(std.get("camera_rotation"))}
    for k, v in std.items():
        if k.startswith("camera_") and isinstance(v, Mapping):
            out[k.removeprefix("camera_")] = {"mm": _worst(v.get("translation")), "deg": _worst(v.get("rotation"))}
    return out


def camera_far_text(cam: str, far: Mapping) -> tuple[str, str]:
    """What a camera far from its mount (the solve's camera_far {mm, deg}) is told, and its fix,
    for the save gate and checks.solve_warnings alike: the mount is the rig's own value (its holes),
    set in its rig.yaml, which lies over config.yaml's design."""
    return (f"camera {cam} is {far['mm']:.0f} mm and {far['deg']:.1f}° from where its mount puts it "
            "(the rig's rig.yaml over config.yaml)",
            f"set cameras.{cam}.mount (distance, height, tilt) in the rig's rig.yaml to the holes the camera is in")


def gate(result: Mapping | None, step: str) -> dict:
    """The save gate for a "camera" (1a) or "rotation" (1b) solve's result (session result.yaml)."""
    out = {"verdict": "block", "fit_px": None, "blocks": [], "warnings": [], "precision": {}, "retake": [],
           "limits": dict(LIMITS)}
    if not result:
        out["blocks"].append("not solved yet")
        return out
    fit = (result.get("camera_fit" if step == "camera" else "fit") or {}).get("reprojection_px")
    fit = float(fit) if fit is not None else math.nan
    out["fit_px"] = None if math.isnan(fit) else round(fit, 3)
    if not math.isfinite(fit) or fit > FIT_BLOCK_PX:
        out["blocks"].append(f"the fit is {fit:.2f} px, over {FIT_BLOCK_PX:g} px" if math.isfinite(fit)
                             else "the solve has no fit")
    elif fit > FIT_WARN_PX:
        out["warnings"].append(f"the fit is {fit:.2f} px ({FIT_WARN_PX:g}-{FIT_BLOCK_PX:g} px: usable, not good)")
    if step == "rotation":
        solved = precision(result)
        out["precision"] = {c: {k: (round(v, 4) if math.isfinite(v) else None) for k, v in p.items()}
                            for c, p in solved.items()}
        if not solved:
            out["blocks"].append("the solve reports no camera precision")
        for c, p in solved.items():
            if p["mm"] > PRECISION_MM or p["deg"] > PRECISION_DEG:
                out["blocks"].append(
                    f"camera {c} is solved to ±{p['mm']:.2f} mm / ±{p['deg']:.2f}° (needs ±{PRECISION_MM:g} mm and "
                    f"±{PRECISION_DEG:g}°)" if math.isfinite(p["mm"] + p["deg"])
                    else f"camera {c}'s precision is unknown")
    for c, far in (result.get("camera_far") or {}).items():
        out["warnings"].append(": ".join(camera_far_text(c, far)))
    out["retake"] = [{"photo": k, "px": round(float(v), 3)}
                     for k, v in sorted((result.get("per_photo_px") or {}).items(), key=lambda kv: -kv[1])
                     if float(v) > RETAKE_PX]
    out["verdict"] = "block" if out["blocks"] else "warn" if out["warnings"] else "ok"
    return out
