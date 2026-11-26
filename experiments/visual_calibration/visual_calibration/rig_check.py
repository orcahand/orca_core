"""The quick rig check: has a camera moved since the rig was calibrated? Seconds, not a sweep.

The operator stands the calibration tower on the plate (not screwed down: its pose on the plate
is not known and not needed) and takes one full-resolution still per camera at whatever angle
the plate is; nothing turns, the turntable may be disconnected. Each camera solves the tower's
pose by itself (PnP on its tiles, the saved lens and tile poses), and the two cameras' relative
pose from those (A -> B) is compared with the saved calibration's (calibration.yaml):

- rotation_deg: the angle between the observed and the saved B-in-A rotation;
- translation_mm: the distance between the observed and the saved B-in-A position (the vector,
  in camera A's frame: translation_delta_mm). Either camera moving shows here: a small turn of
  camera A swings B's position in A's frame by mm, so it says the cameras moved relative to
  each other, not which one;
- reprojection_px: per camera, the RMS (px) between its tiles as found and where the saved
  extrinsics put them when the tower's pose comes from the other camera;
- per camera, its own PnP RMS (px), the corners it used (a misread corner far off the fit is
  dropped) and the tower's faces it saw: each camera must see two (tiles whose normals
  differ by over FACE_DEG), one plane alone leaves its pose ambiguous.

`compare_cameras` is the comparison for any known target seen by both cameras (its points in
the target's own frame and where each camera finds them); the tower is the first target
(`tower_sightings`); a fiducial fixed to the plate could be another. The result is stored in the
rig's folder (`rig_checks.yaml`, every check kept; the tiles each camera found in
`rig_checks/<at>.json`, to solve a check again later), the newest is what the console shows.

`status_line` is the console's line above the Visual calibration page: when the rig's camera
poses went into force (the 1b apply), when that is due again (+ config.yaml
`recalibrate_every_days`), and the last check, marked stale once a calibration was applied since.

Every pass/fail number of this check and of a hand run's drift (hand_study.run_hand.drift) is in
THRESHOLDS below, switched off: until they are set the checks measure and show their numbers,
never block and never warn.
"""
from __future__ import annotations

import json
import os
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np
from orca_core.kinematics.transforms import Transform
from orca_core.utils.utils import read_yaml, write_yaml_atomic

from visual_calibration.calibration_object import CalibrationObject
from visual_calibration.camera import Lens
from visual_calibration.detect import TileDetection
from visual_calibration.rig_config import DEFAULT_CAMERA, RigConfig

# TODO(threshold): placeholders, every one. The owner sets them from real checks and runs; until
# then THRESHOLDS_ON stays False: the numbers are measured and shown, nothing blocks or warns.
THRESHOLDS_ON = False
THRESHOLDS = {
    "check_rotation_deg": 0.3,          # rig check: B-in-A rotation vs the calibration's
    "check_translation_mm": 1.0,        # rig check: B-in-A position vs the calibration's
    "check_reprojection_px": 3.0,       # rig check: a camera's tiles from the other camera's tower pose
    "check_pnp_px": 1.5,                # rig check: a camera's own fit of the tower (PnP RMS)
    "drift_factor": 1.5,                # hand run: the rolling median over this times the baseline ...
    "drift_px": 10.0,                   # ... and over this (px; a good pose fits at ~8-9.5 px)
}
DRIFT_POSES = 8                         # hand run: poses in the baseline and in the rolling window

CHECKS_FILE = "rig_checks.yaml"
CHECKS_DIR = "rig_checks"                # each check's detections, <at>.json, to solve it again later
MIN_CORNERS = 12                        # tile corners a camera must see for its own PnP
MIN_TILE_CORNERS = 4                    # a tile seen with fewer does not count as a face
MIN_FACES = 2                           # tiles with different normals a camera must see: one plane is ambiguous
FACE_DEG = 20.0                         # normals further apart than this are different faces
OUTLIER_PX = 3.0                        # a corner this far off the fit (and 4x the median) is dropped, twice at most
TARGET_TOWER = "tower"


class RigCheckError(ValueError):
    """The check cannot run: the rig not calibrated, a camera seeing too little of the target."""


@dataclass(frozen=True)
class Sighting:
    """One camera's view of a known target: its points in the target's frame (mm) and where the
    camera found them (px), row for row."""
    points: np.ndarray          # (n, 3)
    uv: np.ndarray              # (n, 2)
    detail: Mapping             # what the target says about it (tiles seen ...), for the record


def tower_sightings(rig: RigConfig, detections: Mapping[str, Sequence[TileDetection]],
                    calibration: Mapping | None = None) -> dict[str, Sighting]:
    """The tower's tile corners each camera found, in the tower's frame: the tile poses the rig
    calibration solved (a tile it has none for at its CAD seat)."""
    from visual_calibration.rig_calibration import tile_poses_from_calibration
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    tiles = tile_poses_from_calibration(rig.load_calibration() if calibration is None else calibration)
    out = {}
    for cam, dets in detections.items():
        dets = [d for d in dets if len(d.ids)]
        X = np.vstack([tiles.get(d.tile, obj.tiles[d.tile].pose).apply_to_points(obj.spec.corners[d.ids])
                       for d in dets]) if dets else np.zeros((0, 3))
        uv = np.vstack([d.uv for d in dets]) if dets else np.zeros((0, 2))
        normals = [tiles.get(d.tile, obj.tiles[d.tile].pose).rotation[:, 2] for d in dets
                   if len(d.ids) >= MIN_TILE_CORNERS]
        faces: list[np.ndarray] = []
        for n in normals:
            if all(np.degrees(np.arccos(np.clip(n @ f, -1, 1))) > FACE_DEG for f in faces):
                faces.append(n)
        out[cam] = Sighting(X, uv, {"tiles": sorted(d.tile for d in dets), "faces": len(faces)})
    return out


def _deg(R: np.ndarray) -> float:
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def _rms(d: np.ndarray) -> float:
    return float(np.sqrt((d ** 2).sum(1).mean()))


def solve_pose(lens: Lens, X: np.ndarray, uv: np.ndarray) -> tuple[Transform, float, np.ndarray]:
    """The camera's pose in the target's frame (camera -> target), its RMS (px) and the corners
    kept: PnP, then a refit without the corners far off it (a misread corner), at most twice.
    RigCheckError when OpenCV finds no pose."""
    from visual_calibration.detect import _cv2
    cv2 = _cv2()
    K = np.array([[lens.fx, 0, lens.cx], [0, lens.fy, lens.cy], [0, 0, 1.0]])
    dist = np.array(lens.distortion, float)

    def solve(keep, guess=None):
        if guess is None:
            ok, rv, tv = cv2.solvePnP(X[keep], uv[keep], K, dist, flags=cv2.SOLVEPNP_SQPNP)
        else:
            ok, rv, tv = cv2.solvePnP(X[keep], uv[keep], K, dist, guess[0].copy(), guess[1].copy(), True,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or not (np.isfinite(rv).all() and np.isfinite(tv).all()):
            raise RigCheckError("no pose of the target fits the corners found: the tower in view, the lens calibrated?")
        return rv, tv

    def errors(rv, tv):
        return np.linalg.norm(cv2.projectPoints(X, rv, tv, K, dist)[0].reshape(-1, 2) - uv, axis=1)

    keep = np.ones(len(X), bool)
    rv, tv = solve(keep)
    rv, tv = solve(keep, (rv, tv))
    err = errors(rv, tv)
    for _ in range(2):                          # drop the corners far off, refit; once more from that fit
        near = err <= max(OUTLIER_PX, 4.0 * float(np.median(err)))
        if near.sum() < MIN_CORNERS or (near == keep).all():
            break
        keep = near
        rv, tv = solve(keep, (rv, tv))
        err = errors(rv, tv)
    R = cv2.Rodrigues(rv)[0]
    pose = Transform.from_rotation_translation(R.T, (-R.T @ tv).ravel())
    return pose, float(np.sqrt((err[keep] ** 2).mean())), keep


def compare_cameras(sightings: Mapping[str, Sighting], lenses: Mapping[str, Lens],
                    poses: Mapping[str, Transform], cams: tuple[str, str]) -> dict:
    """A known target seen by both cameras against the saved calibration (`lenses`, `poses`:
    camera -> rig frame): the numbers of the module docstring. The target's pose is solved in
    each camera alone, so it may sit anywhere."""
    a, b = cams
    for c in cams:
        n = len(sightings[c].points)
        if n < MIN_CORNERS:
            raise RigCheckError(f"camera {c} sees {n} target corners (needs {MIN_CORNERS}): the tower on the "
                                f"plate, in view of both cameras?")
        faces = sightings[c].detail.get("faces", MIN_FACES)
        if faces < MIN_FACES:
            raise RigCheckError(f"camera {c} sees {faces} face{'' if faces == 1 else 's'} of the tower "
                                f"({', '.join(sightings[c].detail.get('tiles', []))}): turn the tower so each camera "
                                f"sees two faces")
    seen = {c: solve_pose(lenses[c], sightings[c].points, sightings[c].uv) for c in cams}   # camera -> target
    observed = seen[a][0].inverse() @ seen[b][0]          # B in A, from the target
    saved = poses[a].inverse() @ poses[b]                 # B in A, from the calibration

    def reprojected(src: str, dst: str) -> float:
        """dst's points where the target's pose from src, through the saved extrinsics, puts them."""
        target_in_dst = poses[dst].inverse() @ poses[src] @ seen[src][0].inverse()
        keep = seen[dst][2]
        return _rms(lenses[dst].project(target_in_dst.apply_to_points(sightings[dst].points[keep]))
                    - sightings[dst].uv[keep])

    return {"pair": [a, b],
            "rotation_deg": round(_deg(saved.rotation.T @ observed.rotation), 4),
            "translation_mm": round(float(np.linalg.norm(observed.translation - saved.translation)), 3),
            "translation_delta_mm": [round(float(v), 3) for v in observed.translation - saved.translation],
            "reprojection_px": {b: round(reprojected(a, b), 3), a: round(reprojected(b, a), 3)},
            "cameras": {c: {"corners": int(seen[c][2].sum()), "dropped": int((~seen[c][2]).sum()),
                            "pnp_px": round(seen[c][1], 3), **dict(sightings[c].detail)} for c in cams}}


def warnings(numbers: Mapping) -> list[str]:
    """What a check's numbers break of THRESHOLDS; nothing while they are off."""
    if not THRESHOLDS_ON:
        return []
    t, out = THRESHOLDS, []
    if numbers["rotation_deg"] > t["check_rotation_deg"]:
        out.append(f"the cameras turned {numbers['rotation_deg']:.2f}° relative to each other since the calibration")
    if numbers["translation_mm"] > t["check_translation_mm"]:
        out.append(f"the cameras moved {numbers['translation_mm']:.1f} mm relative to each other since the calibration")
    out += [f"camera {c}'s tiles land {px:.1f} px off" for c, px in numbers["reprojection_px"].items()
            if px > t["check_reprojection_px"]]
    out += [f"camera {c}'s own fit of the tower is {v['pnp_px']:.1f} px: a tile not flat or blurred, or the lens off"
            for c, v in (numbers.get("cameras") or {}).items() if v["pnp_px"] > t["check_pnp_px"]]
    return out


def drift_warning(baseline_px: float | None, current_px: float | None) -> str | None:
    """A hand run's fit residual grown since its start (hand_study.run_hand.drift): what to say, or
    None (always while the thresholds are off). Warn only: the run goes on as it is."""
    if not THRESHOLDS_ON or baseline_px is None or current_px is None:
        return None
    if current_px > THRESHOLDS["drift_factor"] * baseline_px and current_px > THRESHOLDS["drift_px"]:
        return (f"the hand's fit has grown from {baseline_px:.1f} px to {current_px:.1f} px since the run began: "
                "a camera or the hand's mount may have moved")
    return None


def _cameras(rig: RigConfig) -> tuple[str, str]:
    names = sorted(rig.active_cameras, key=lambda c: (c != DEFAULT_CAMERA, c))
    if len(names) < 2:
        raise RigCheckError(f"the check compares two cameras; the rig has {', '.join(names) or 'none'} enabled")
    return names[0], names[1]


def rotation_applied_at(rig: RigConfig, calibration: Mapping) -> datetime | None:
    """When the camera poses in force went into force: the 1b (rotation) apply (`rotation_applied_at`,
    session.apply). A calibration.yaml from before that key: its rotation session's solve
    (sessions/<rotation_session>/result.yaml), else, with no lens applied since, its
    `calibrated_at`; None without a rotation step."""
    if calibration.get("rotation_applied_at"):
        return _when(calibration["rotation_applied_at"])
    sid = calibration.get("rotation_session")
    if not sid:
        return None
    if rig.home is not None and "/" not in str(sid) and ".." not in str(sid):
        result = read_yaml(os.path.join(rig.own_file("sessions"), str(sid), "result.yaml")) or {}
        if _when(result.get("calibrated_at")):
            return _when(result["calibrated_at"])
    return None if calibration.get("camera_applied_at") else _when(calibration.get("calibrated_at"))


def saved_cameras(rig: RigConfig, calibration: Mapping | None = None) -> tuple[tuple[str, str], dict, dict]:
    """The two cameras the check compares, with their saved lenses and poses (camera -> rig);
    RigCheckError when the rig calibration does not have both, or when a lens (1a) was applied
    after the poses (1b) in force: those were solved with the lens before (said before any photo
    is taken). A lens applied with no date for the poses counts as applied after them."""
    from visual_calibration.rig_calibration import camera_block, camera_from_calibration, lens_from_calibration
    cal = rig.load_calibration() if calibration is None else calibration
    lens_at, poses_at = _when(cal.get("camera_applied_at")), rotation_applied_at(rig, cal)
    if lens_at and (poses_at is None or lens_at > poses_at):
        raise RigCheckError("the lens (1a) was applied after the camera poses (1b): calibrate the rotation (1b) "
                            "again after a new lens")
    cams = _cameras(rig)
    lenses, poses = {}, {}
    for c in cams:
        pose = camera_from_calibration(cal, c)
        if pose is None or not (camera_block(cal, c).get("lens") or {}).get("fx"):
            raise RigCheckError(f"camera {c} is not calibrated: calibrate the rig (1a + 1b with both cameras) first")
        lenses[c], poses[c] = lens_from_calibration(cal, c), pose
    return cams, lenses, poses


def check(rig: RigConfig, detections: Mapping[str, Sequence[TileDetection]], now: datetime | None = None) -> dict:
    """The tower's tiles found in one still per camera against the rig calibration: the record
    `save` keeps (numbers, `warnings`, the calibration it was compared with; `detections` the
    tiles found, which `save` puts in a file of their own). Raises RigCheckError."""
    cal = rig.load_calibration()
    cams, lenses, poses = saved_cameras(rig, cal)
    missing = [c for c in cams if c not in detections]
    if missing:
        raise RigCheckError(f"no still from camera {', '.join(missing)}")
    numbers = compare_cameras(tower_sightings(rig, detections, cal), lenses, poses, cams)
    return {"at": (now or datetime.now()).isoformat(timespec="seconds"), "target": TARGET_TOWER,
            "calibrated_at": cal.get("calibrated_at"), "rotation_session": cal.get("rotation_session"), **numbers,
            "thresholds": "on" if THRESHOLDS_ON else "off", "warnings": warnings(numbers),
            "detections": {c: [{"tile": d.tile, "ids": np.asarray(d.ids).tolist(),
                                "uv": np.round(np.asarray(d.uv, float), 3).tolist()} for d in dets]
                           for c, dets in detections.items()}}


def check_frames(rig: RigConfig, frames: Mapping[str, np.ndarray], detector, now: datetime | None = None) -> dict:
    """`check` on one still per camera (detect.TileDetector finds the tiles); RigCheckError when a
    camera's frames are not the size its lens was calibrated at (another camera mode)."""
    _, lenses, _ = saved_cameras(rig)
    for c, img in frames.items():
        if c in lenses and (img.shape[1], img.shape[0]) != tuple(lenses[c].size):
            raise RigCheckError(f"camera {c} sends {img.shape[1]}x{img.shape[0]} frames, its lens was calibrated "
                                f"at {lenses[c].size[0]}x{lenses[c].size[1]}: set the camera's mode back "
                                "(cameras.<c>.resolution), or calibrate the rig again")
    return check(rig, {c: detector.detect(img) for c, img in frames.items()}, now)


def history(rig: RigConfig) -> list[dict]:
    """Every check kept in the rig's folder, oldest first (none without a rig id)."""
    if rig.home is None:
        return []
    return list((read_yaml(rig.own_file(CHECKS_FILE)) or {}).get("checks") or [])


def save(rig: RigConfig, record: Mapping) -> dict:
    """Keep a check in the rig's folder (RigConfigError when the rig has no id): its record in
    rig_checks.yaml, its detections in rig_checks/<at>.json (the record names the file). Returns
    the record kept. One writer at a time (the console's rig lock); each file is written whole."""
    path = rig.own_file(CHECKS_FILE)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    record = dict(record)
    found = record.pop("detections", None)
    if found is not None:
        name = f"{CHECKS_DIR}/{str(record['at']).replace(':', '')}.json"
        os.makedirs(rig.own_file(CHECKS_DIR), exist_ok=True)
        tmp = Path(rig.own_file(name + ".tmp"))
        tmp.write_text(json.dumps(found))
        os.replace(tmp, rig.own_file(name))
        record["detections"] = name
    write_yaml_atomic(path, {"checks": [*history(rig), record]})
    return record


def detections_of(rig: RigConfig, record: Mapping) -> dict[str, list[TileDetection]]:
    """A kept check's detections back, to solve it again (another calibration, other numbers)."""
    data = json.loads(Path(rig.own_file(record["detections"])).read_text())
    return {c: [TileDetection(d["tile"], np.array(d["ids"], int), np.array(d["uv"], float), 0) for d in dets]
            for c, dets in data.items()}


def last(rig: RigConfig) -> dict | None:
    return (history(rig) or [None])[-1]


def _when(value) -> datetime | None:
    """A date from calibration.yaml or a check as this computer's local time, naive (the rig's
    solves write naive local times; one with a zone is turned into local time); None if unreadable."""
    if not isinstance(value, datetime):
        try:
            value = datetime.fromisoformat(str(value)) if value else None
        except ValueError:
            return None
    if value is not None and value.tzinfo is not None:
        value = value.astimezone().replace(tzinfo=None)
    return value


def status_line(rig: RigConfig, now: datetime | None = None) -> dict:
    """The rig's state in one line for the console: when its camera poses went into force (the 1b
    apply; a lens-only 1a on top does not count), when that is due again (`due`: past that, or never
    calibrated), its last check and whether that was against the calibration in force (`stale`:
    an apply since, its numbers no longer say anything), whether the thresholds are on."""
    now = now or datetime.now()
    cal = rig.load_calibration()
    at = rotation_applied_at(rig, cal)
    every = rig.recalibrate_every_days
    due_at = at + timedelta(days=every) if at else None
    check = last(rig)
    if check is not None:
        check = {**check, "stale": _when(check.get("calibrated_at")) != _when(cal.get("calibrated_at"))}
    return {"calibrated_at": at.isoformat(timespec="seconds") if at else None, "recalibrate_every_days": every,
            "due_at": due_at.isoformat(timespec="seconds") if due_at else None,
            "due": due_at is None or now >= due_at, "last_check": check, "thresholds_on": THRESHOLDS_ON}
