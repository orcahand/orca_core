"""One-time rig setup: everything a newly built rig needs before step 1, in order, so a rig
works out of the box. The UI's setup step and this CLI run the same functions.

1. usb:       every camera of the configured model on USB, its link speed (USB 3 or not), its
              OpenCV index, which config camera it is assigned to.
2. identify:  which physical camera is a and which is b, from one frame each of the tower:
              each camera's pose (single view, tower frame) matched to the mounts in config.yaml.
3. place:     where each camera sits against its mount (distance, height, tilt, aim): what to
              move, and when it is within tolerance, to lock it (then check again).
4. exposure:  the shortest flicker-safe exposure that lights the tiles (no clipping).
5. focus:     the focus where every visible tile is sharp together (uvc.tune_focus).
6. turntable: the rig's board and motor; whether turntable_calibration.yaml is this motor's.
7. tour:      a few plate stops: every tile seen by some camera.

Findings go to the rig's local.yaml (rig_config.RigConfig.save_local), never config.yaml.

    python -m visual_calibration.setup usb
    python -m visual_calibration.setup all --save          # needs the tower on the plate
"""
from __future__ import annotations

import itertools
import json
import math
import time
from collections.abc import Callable, Mapping

import numpy as np

from visual_calibration.checks import warning
from visual_calibration.uvc import (CameraSettingsError, frame_stats, location_path, unique_id, usb_devices,
                                    avfoundation_ids)

USB3_BPS = 5e9
USB2_SIZE = (1920, 1080)
POSITION_TOL_MM = 5.0
TILT_TOL_DEG = 1.5
AIM_TOL_DEG = 3.0              # the solver holds the camera rotation within 5°; this keeps the tower centred
TARGET_BRIGHTNESS = 50.0       # mean over the tiles' pattern (half black): ~100 on the white squares
MAX_CLIPPED = 0.002
FLICKER_PERIOD = {1: 100, 2: 83}   # uvc power_line_frequency 1 = 50 Hz, 2 = 60 Hz -> exposure units (100 µs)


# 1. USB ---------------------------------------------------------------------------------------

def cameras_on_usb(rig, devices: list[dict] | None = None, av_ids: list[str] | None = None) -> list[dict]:
    """Every USB device of a configured camera model: serial, port, link speed, OpenCV index and
    the config camera whose serial it has (None: not assigned yet)."""
    devices = usb_devices() if devices is None else devices
    av = sorted(i.lower() for i in (avfoundation_ids() if av_ids is None else av_ids))
    models = {(int(c["uvc"]["device"]["vendor"]), int(c["uvc"]["device"]["product"])) for c in rig.cameras.values()}
    by_serial = {str(c["uvc"]["device"].get("serial")): n for n, c in rig.cameras.items()
                 if c["uvc"]["device"].get("serial") is not None}
    out = []
    for d in devices:
        if (d.get("vendor"), d.get("product")) not in models:
            continue
        uid = unique_id(d).lower()
        bus, ports = location_path(int(d.get("location", 0)))
        link = d.get("link_bps")
        out.append({"serial": d.get("serial"), "name": d.get("name"), "location": d.get("location"),
                    "bus": bus, "ports": ports, "link_mbps": None if link is None else round(link / 1e6),
                    "usb3": None if link is None else link >= USB3_BPS,
                    "opencv_index": av.index(uid) if uid in av else None,
                    "camera": by_serial.get(str(d.get("serial")))})
    return sorted(out, key=lambda c: (c["camera"] or "~", str(c["serial"])))


def usb_warnings(rig, found: list[dict]) -> list[dict]:
    """What is wrong with the cameras on USB, with the fix."""
    w = []
    for c in found:
        who = f"camera {c['camera']}" if c["camera"] else f"camera {c['serial']}"
        if c["usb3"] is False:
            w.append(warning("usb2_link", "error",
                             f"{who} runs at {c['link_mbps']} Mb/s (USB 2): no 4K, sweeps fail their size check.",
                             "Use a USB 3 cable (marked 5/10/20/40 Gbps, SS or Thunderbolt; most USB-C charging "
                             "cables are USB 2) straight into the computer, not through a USB 2 hub or an AV adapter's "
                             "USB-A port.", serial=c["serial"], link_mbps=c["link_mbps"]))
        if c["opencv_index"] is None:
            w.append(warning("not_a_video_device", "error", f"{who} is on USB but not listed as a camera.",
                             "Replug it; allow camera access for this app (System Settings > Privacy > Camera).",
                             serial=c["serial"]))
    active = rig.active_cameras
    assigned = {c["camera"] for c in found if c["camera"]}
    for name in active:
        serial = rig.cameras[name]["uvc"]["device"].get("serial")
        if serial is not None and name not in assigned:
            w.append(warning("camera_missing", "error", f"camera {name} (serial {serial}) is not plugged in.",
                             "Plug it in, or run identify if a camera was swapped.", camera=name))
    if len(found) < len(active):
        w.append(warning("too_few_cameras", "error", f"{len(found)} of {len(active)} cameras on USB.",
                         "Plug in every camera (or set enabled: false for one that is not built)."))
    unassigned = [c for c in found if not c["camera"]]
    if unassigned and len(found) > 1:
        w.append(warning("cameras_unassigned", "warning",
                         f"{len(unassigned)} camera(s) not assigned to a mount: two of one model cannot be told apart.",
                         "Run identify with the calibration tower on the plate."))
    return w


# 2./3. single-view pose, identify, placement ---------------------------------------------------

def single_view_pose(obj, detections, size: tuple[int, int], diagonal_fov_deg: float = 90.0,
                     lens=None) -> dict | None:
    """The camera's pose from one frame of the tower (tower frame), and what does not depend on
    how the tower is turned: distance from the axis, height, tilt, roll, aim. A calibrated `lens`
    is held; else the focal length from the nominal field of view is held and k1 fitted (one view
    cannot tell focal length from distance when most tiles face the camera). None with fewer
    than 12 corners."""
    import cv2
    pts = [(obj.tiles[d.tile].pose.apply_to_points(obj.spec.corners[d.ids]), d.uv) for d in detections]
    if sum(len(p[0]) for p in pts) < 12:
        return None
    X = np.vstack([p[0] for p in pts]).astype(np.float64)
    x = np.vstack([p[1] for p in pts]).astype(np.float64)
    w, h = size
    if lens is not None:
        K = np.array([[lens.fx, 0, lens.cx], [0, lens.fy, lens.cy], [0, 0, 1.0]])
        dist = np.array(lens.dist, float)
        ok, rv, tv = cv2.solvePnP(X, x, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        rv, tv = rv.ravel(), tv.ravel()
    else:
        f0 = math.hypot(w, h) / 2 / math.tan(math.radians(diagonal_fov_deg) / 2)
        K = np.array([[f0, 0, w / 2], [0, f0, h / 2], [0, 0, 1.0]])
        flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH | cv2.CALIB_ZERO_TANGENT_DIST
                 | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3 | cv2.CALIB_FIX_PRINCIPAL_POINT)
        _, K, dist, rvs, tvs = cv2.calibrateCamera([X.astype(np.float32)], [x.astype(np.float32)], (w, h), K,
                                                   np.zeros(5), flags=flags)
        rv, tv = rvs[0].ravel(), tvs[0].ravel()
    R, _ = cv2.Rodrigues(rv)
    C = -R.T @ tv
    ax = R.T @ np.array([0.0, 0.0, 1.0])
    up = R @ np.array([0.0, 0.0, 1.0])
    r = math.hypot(C[0], C[1])
    to_axis = -C[:2] / max(r, 1e-9)
    horiz = ax[:2] / max(np.linalg.norm(ax[:2]), 1e-9)
    s = -(C[:2] @ ax[:2]) / max(ax[:2] @ ax[:2], 1e-9)
    proj, _ = cv2.projectPoints(X, rv, tv, K, dist)
    rms = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - x) ** 2, axis=1))))
    return {"radius_mm": round(r, 1), "height_mm": round(float(C[2]), 1),
            "tilt_down_deg": round(math.degrees(math.asin(-ax[2])), 2),
            "aim_off_axis_deg": round(math.degrees(math.atan2(horiz[0] * to_axis[1] - horiz[1] * to_axis[0],
                                                              horiz @ to_axis)), 2),
            "aim_height_mm": round(float(C[2] + s * ax[2]), 1),
            "image_roll_deg": round(math.degrees(math.atan2(up[0], -up[1])), 1),
            "azimuth_in_tower_deg": round(math.degrees(math.atan2(C[1], C[0])), 1),
            "fx": round(float(K[0, 0]), 1), "rms_px": round(rms, 2), "corners": int(len(X)),
            "tiles": sorted(d.tile for d in detections)}


def nominal_view(rig, cam: str) -> dict:
    """The mount's lens position as the same invariants: distance, height, tilt."""
    n = rig.nominal_of(cam)
    p, t = np.array(n["position"], float), np.array(n["look_at"], float)
    r = math.hypot(p[0], p[1])
    return {"radius_mm": round(r, 1), "height_mm": round(float(p[2]), 1),
            "tilt_down_deg": round(math.degrees(math.atan2(p[2] - t[2], r)), 2)}


def _cost(pose: Mapping, nominal: Mapping) -> float:
    return (abs(pose["radius_mm"] - nominal["radius_mm"]) / 20.0 + abs(pose["height_mm"] - nominal["height_mm"]) / 20.0
            + abs(pose["tilt_down_deg"] - nominal["tilt_down_deg"]) / 5.0)


def identify(rig, poses: Mapping[str, dict | None]) -> dict:
    """Which serial is which camera: the assignment of seen cameras to the configured mounts with
    the least pose difference. {assignment: {camera: serial}, confident, margin, unseen}."""
    seen = {s: p for s, p in poses.items() if p}
    cams = rig.active_cameras
    nominal = {c: nominal_view(rig, c) for c in cams}
    options = []
    for perm in itertools.permutations(cams, min(len(seen), len(cams))):
        pairs = list(zip(seen, perm))
        options.append((sum(_cost(seen[s], nominal[c]) for s, c in pairs), {c: s for s, c in pairs}))
    options.sort(key=lambda o: o[0])
    if not options or not seen:
        return {"assignment": {}, "confident": False, "margin": 0.0, "unseen": sorted(poses)}
    margin = options[1][0] - options[0][0] if len(options) > 1 else float("inf")
    return {"assignment": options[0][1], "confident": margin >= 2.0 or len(options) == 1,
            "margin": round(margin, 2) if math.isfinite(margin) else None,
            "unseen": sorted(s for s, p in poses.items() if not p)}


def _hole(value: float, opt: Mapping | None) -> float | None:
    if not opt:
        return None
    k = round((value - opt["min"]) / opt["step"])
    return float(min(max(opt["min"] + k * opt["step"], opt["min"]), opt["max"]))


def placement(rig, cam: str, pose: Mapping) -> dict:
    """The camera against its mount: what to move (holes, tilt, aim), or that it can be locked."""
    m = rig.cameras[cam].get("mount") or {}
    dx, dz = m.get("lens_offset", [0.0, 0.0])
    nom = nominal_view(rig, cam)
    opts = m.get("options") or {}
    found = {"distance": pose["radius_mm"] - dx, "height": pose["height_mm"] - dz, "tilt": pose["tilt_down_deg"]}
    want = {"distance": float(m.get("distance", 0.0)), "height": float(m.get("height", 0.0)), "tilt": float(m.get("tilt", 0.0))}
    advice, ok = [], True
    for key, label, toward in (("distance", "rail slider", ("toward the axis", "away from the axis")),
                               ("height", "mast", ("down", "up"))):
        d = found[key] - want[key]
        if abs(d) <= POSITION_TOL_MM:
            continue
        ok = False
        hole = _hole(found[key], opts.get(key))
        steps = round(d / opts[key]["step"]) if key in opts else None
        where = toward[0] if d > 0 else toward[1]
        if steps:
            advice.append(f"{label}: {abs(steps)} hole{'s' if abs(steps) > 1 else ''} {where} "
                          f"(it is at ~{hole:g}, the config says {want[key]:g}); or keep it and set mount.{key}: {hole:g}")
        else:
            advice.append(f"{label}: {abs(d):.0f} mm {where} (found {found[key]:.0f}, the config says {want[key]:g})")
    dt = found["tilt"] - want["tilt"]
    if abs(dt) > TILT_TOL_DEG:
        ok = False
        advice.append(f"tilt: {abs(dt):.1f}° {'up' if dt > 0 else 'down'} (it looks {found['tilt']:.1f}° down, "
                      f"the config says {want['tilt']:g}°)")
    if abs(pose["aim_off_axis_deg"]) > AIM_TOL_DEG:
        ok = False
        advice.append(f"aim: turn it {abs(pose['aim_off_axis_deg']):.1f}° so it looks at the turntable axis "
                      f"(the axis is {'left' if pose['aim_off_axis_deg'] > 0 else 'right'} of the image centre line)")
    lock = ("Within tolerance: lock it now (tighten the 1/4\" camera screw, the slider and mast bolts), "
            "then check again: tightening can move it.") if ok else None
    return {"camera": cam, "ok": ok, "found": {k: round(v, 1) for k, v in found.items()}, "want": want,
            "nominal_lens": nom, "advice": advice, "lock": lock,
            "holes": {k: _hole(found[k], opts.get(k)) for k in opts}}


# 4. exposure ----------------------------------------------------------------------------------

def tune_exposure(cam, grab: Callable[[], np.ndarray], detector, power_line_frequency: int = 1,
                  periods: int = 6, settle_s: float = 0.8, sleep: Callable[[float], None] | None = None) -> dict:
    """Manual exposure in whole flicker periods (10 ms at 50 Hz, 8.3 ms at 60 Hz), gain 0: the
    shortest that brings the tiles to TARGET_BRIGHTNESS without clipping, else the brightest that
    does not clip. Leaves the camera there."""
    sleep = sleep or time.sleep
    unit = FLICKER_PERIOD.get(int(power_line_frequency), 100)
    cam.set("auto_exposure_mode", 1)
    cam.set("gain", 0)
    rows = []
    for k in range(1, periods + 1):
        cam.set("absolute_exposure_time", unit * k)
        sleep(settle_s)
        gray = grab()
        gray = gray if gray.ndim == 2 else gray.mean(2).astype(np.uint8)
        st = frame_stats(gray, detector.detect(gray), detector.obj)
        rows.append({"exposure": unit * k, "brightness": round(st["brightness"], 1), "clipped": round(st["clipped"], 5),
                     "corners": sum(t["corners"] for t in st["tiles"].values())})
        if st["brightness"] >= TARGET_BRIGHTNESS and st["clipped"] <= MAX_CLIPPED:
            break
        if st["clipped"] > MAX_CLIPPED:
            break
    fine = [r for r in rows if r["clipped"] <= MAX_CLIPPED and r["corners"]]
    if not fine:
        raise CameraSettingsError("exposure: the tiles clip even at the shortest exposure, or no tile is seen")
    reached = [r for r in fine if r["brightness"] >= TARGET_BRIGHTNESS]
    pick = reached[0] if reached else fine[-1]
    cam.set("absolute_exposure_time", pick["exposure"])
    return {"exposure": pick["exposure"], "brightness": pick["brightness"], "dim": not reached, "sweep": rows}


# 5. focus ---------------------------------------------------------------------------------------

def focus_coarse_fine(cam, grab: Callable, detector, letters: Mapping | None = None, lo: int = 0, hi: int = 120,
                      coarse: int = 8, fine: int = 2, **kw) -> dict:
    """uvc.tune_focus every `coarse` over lo..hi, then every `fine` around the best: a lens whose
    sharp range is narrow (a few units) is not stepped over, at a quarter of the frames."""
    from visual_calibration.uvc import tune_focus
    first = tune_focus(cam, grab, detector, range(lo, hi + 1, coarse), letters=letters, **kw)
    f = first["focus"]
    second = tune_focus(cam, grab, detector, range(max(lo, f - coarse), min(hi, f + coarse) + 1, fine),
                        letters=letters, **kw)
    return {**second, "coarse": first["sweep"]}


# 6. turntable ---------------------------------------------------------------------------------

def turntable_status(rig, bus=None) -> dict:
    """Whether turntable_calibration.yaml belongs to the board and motor on USB."""
    from orca_core.utils.utils import read_yaml
    cal = read_yaml(rig.turntable_calibration_path) or {}
    out = {"calibrated": bool(cal.get("zero_in_turn_deg") is not None), "board": None, "warnings": []}
    if bus is None:
        return out
    out["board"] = {"port": bus.port, "usb_serial": bus.usb_serial, "motor_id": bus.motor_id, "model": bus.model,
                    "baudrate": bus.baudrate}
    if not out["calibrated"]:
        out["warnings"].append(warning("turntable_uncalibrated", "error", "The turntable motor is not calibrated.",
                                       "Run the motor calibration (homes into the stop 3x, runs the travel)."))
    else:
        mine = (cal.get("board") or {}).get("usb_serial") == bus.usb_serial and \
            int((cal.get("motor") or {}).get("id", -1)) == bus.motor_id
        if not mine:
            out["warnings"].append(warning(
                "turntable_other_motor", "error",
                "turntable_calibration.yaml is from another board or motor "
                f"(board {(cal.get('board') or {}).get('usb_serial')}, motor {(cal.get('motor') or {}).get('id')}).",
                "Run the motor calibration for this rig."))
        out["mine"] = mine
    return out


# 7. tour ------------------------------------------------------------------------------------------

def tour(turntable, grabs: Mapping[str, Callable], detector, letters: Mapping, stops=range(0, 316, 45),
         settle_s: float = 1.0, on_stop: Callable | None = None) -> dict:
    """Turn through `stops`, one frame per camera: the tiles each sees. Every tile must be seen by
    some camera (and each camera should see 3+ tiles at every stop)."""
    rows, seen = [], {}
    for a in stops:
        s = turntable.move(float(a), settle_s=settle_s)
        row = {"stop": float(a), "angle": round(s.angle, 2), "cameras": {}}
        for c, g in grabs.items():
            img = g()
            dets = detector.detect(img)
            row["cameras"][c] = {letters.get(d.tile, d.tile): len(d.ids) for d in dets}
            for d in dets:
                seen.setdefault(letters.get(d.tile, d.tile), set()).add(c)
            if on_stop:
                on_stop(a, c, img, dets)
        rows.append(row)
    missing = sorted(set(letters.values()) - set(seen))
    thin = [(r["stop"], c) for r in rows for c, t in r["cameras"].items() if len(t) < 3]
    w = []
    if missing:
        w.append(warning("tiles_unseen", "error", f"tiles {', '.join(missing)} not seen by any camera.",
                         "Check those tiles are on the tower and the cameras' placement."))
    if thin:
        w.append(warning("few_tiles", "warning", f"{len(thin)} views with fewer than 3 tiles.",
                         "Check focus, exposure and placement.", views=thin))
    return {"stops": rows, "seen": {k: sorted(v) for k, v in sorted(seen.items())}, "missing": missing, "warnings": w}


# records -----------------------------------------------------------------------------------------

def _status(warnings) -> str:
    sev = {w["severity"] for w in warnings}
    return "error" if "error" in sev else "warn" if sev else "ok"


def record(rig, item: str, payload: Mapping) -> None:
    """An item's last result into local.yaml setup:<item> (what the UI's setup page shows)."""
    from datetime import datetime
    rig.save_local({"setup": {item: {**payload, "at": datetime.now().isoformat(timespec="seconds")}}})


# CLI ----------------------------------------------------------------------------------------------

def main() -> None:
    import argparse

    from visual_calibration.calibration_object import CalibrationObject
    from visual_calibration.detect import TileDetector
    from visual_calibration.rig_config import RigConfig
    from visual_calibration.sweep import REFERENCE_STOP, Webcam, _plain
    from visual_calibration.turntable import Turntable, find_rig_bus
    from visual_calibration.uvc import Uvcc, ensure, opencv_index, tune_focus
    from orca_core.utils.utils import read_yaml

    ap = argparse.ArgumentParser(description="One-time rig setup (see the module docstring).")
    ap.add_argument("step", choices=["usb", "identify", "place", "exposure", "focus", "turntable", "tour", "all"])
    ap.add_argument("--save", action="store_true", help="write what was found to the rig's local.yaml")
    ap.add_argument("--size", type=int, nargs=2, metavar=("W", "H"), help="capture size (default: the config's)")
    args = ap.parse_args()
    rig = RigConfig.load()
    out: dict = {}
    found = cameras_on_usb(rig)
    out["usb"] = {"cameras": found, "warnings": usb_warnings(rig, found)}
    if args.save:
        record(rig, "usb", {"status": _status(out["usb"]["warnings"]),
                            "cameras": [{k: c[k] for k in ("serial", "camera", "link_mbps", "opencv_index")} for c in found]})
    if args.step == "usb":
        print(json.dumps(_plain(out), indent=1))
        return
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    det = TileDetector(obj)
    letters = rig.raw["calibration_object"].get("letters") or {}
    t = None
    try:
        if args.step in ("turntable", "all", "place", "identify", "exposure", "focus", "tour"):
            tt = rig.raw["turntable"]
            try:
                bus = find_rig_bus(tt, None, None, read_yaml(rig.turntable_calibration_path) or {})
            except Exception as e:                  # noqa: BLE001 - reported, the cameras still get set up
                bus, out["turntable"] = None, {"error": str(e)}
            if bus is not None:
                out["turntable"] = turntable_status(rig, bus)
            if args.save:
                tw = (out["turntable"] or {}).get("warnings") or ([warning("rig_board_missing", "error", out["turntable"]["error"])]
                                                                 if "error" in out["turntable"] else [])
                record(rig, "turntable", {"status": _status(tw), "calibrated": out["turntable"].get("calibrated", False),
                                          "board": out["turntable"].get("board"), "codes": [w["code"] for w in tw]})
                if args.step != "turntable" and out["turntable"].get("mine", False):
                    t = Turntable.open(tt, calibration_path=rig.turntable_calibration_path)
                    t.move(REFERENCE_STOP)
        if args.step == "turntable":
            print(json.dumps(_plain(out), indent=1))
            return
        dev0 = next(iter(rig.cameras.values()))["uvc"]["device"]
        device = {"vendor": dev0["vendor"], "product": dev0["product"]}
        grabs = {}
        full = tuple(next(iter(rig.cameras.values()))["resolution"])
        for c in found:                                     # a USB 2 link gives 1080p at most
            size = tuple(args.size) if args.size else (full if c["usb3"] is not False else USB2_SIZE)
            grabs[c["serial"]] = Webcam(opencv_index({**device, "serial": c["serial"]}), size).grab
        poses = {}
        for s, g in grabs.items():
            img = g()
            poses[s] = single_view_pose(obj, det.detect(img), (img.shape[1], img.shape[0]),
                                        float(next(iter(rig.cameras.values())).get("diagonal_fov_deg", 90.0)))
        ident = identify(rig, poses)
        out["identify"] = {**ident, "poses": poses}
        assignment = ident["assignment"]
        if args.save and ident["confident"]:
            rig.save_local({"cameras": {c: {"uvc": {"device": {"serial": s}}} for c, s in assignment.items()}})
            rig = RigConfig.load()
        if args.save:
            record(rig, "identify", {"status": "ok" if ident["confident"] else "warn", "assignment": assignment,
                                     "confident": ident["confident"], "saved": bool(ident["confident"])})
        out["place"] = {c: placement(rig, c, poses[s]) for c, s in assignment.items() if poses.get(s)}
        if args.save:                                       # green only after a check with the screws locked (the UI)
            record(rig, "align", {c: {"status": "warn" if p["ok"] else "error", "locked": False, "found": p["found"]}
                                  for c, p in out["place"].items()})
        if args.step in ("exposure", "focus", "all"):
            for c, s in assignment.items():
                u = Uvcc.from_config({**rig.cameras[c]["uvc"], "device": {**rig.cameras[c]["uvc"]["device"], "serial": s}})
                ensure(u, rig.cameras[c]["uvc"], True)
                if args.step in ("exposure", "all"):
                    e = tune_exposure(u, grabs[s], det, int(rig.cameras[c]["uvc"].get("power_line_frequency", 1)))
                    out.setdefault("exposure", {})[c] = e
                    if args.save:
                        rig.save_local({"cameras": {c: {"uvc": {"absolute_exposure_time": e["exposure"]}}}})
                        record(rig, "exposure", {c: {"status": "warn" if e["dim"] else "ok", "exposure": e["exposure"],
                                                     "brightness": e["brightness"]}})
                if args.step in ("focus", "all"):
                    f = focus_coarse_fine(u, grabs[s], det, letters)
                    out.setdefault("focus", {})[c] = f
                    if args.save:
                        rig.save_local({"cameras": {c: {"uvc": {"absolute_focus": f["focus"]}}}})
                        record(rig, "focus", {c: {"status": "ok" if f["worst"] >= 0.8 else "warn", "focus": f["focus"],
                                                  "worst": f["worst"], "mean": f["mean"]}})
        if args.step in ("tour", "all") and t is not None:
            out["tour"] = tour(t, {c: grabs[s] for c, s in assignment.items()}, det, letters)
            if args.save:
                record(rig, "tour", {"status": _status(out["tour"]["warnings"]), "seen": out["tour"]["seen"],
                                     "missing": out["tour"]["missing"], "stops": out["tour"]["stops"],
                                     "warnings": out["tour"]["warnings"]})
    finally:
        if t is not None:
            t.close()
    print(json.dumps(_plain(out), indent=1))


if __name__ == "__main__":
    main()
