"""The quick rig check on synthetic stills: the tower anywhere on the plate, camera B where the
calibration has it or moved by a known amount; the numbers must say exactly that. And what the
console's status line says of the calibration's age and the last check."""
import re
import shutil
from pathlib import Path
from datetime import datetime

import numpy as np
import pytest
import yaml

pytest.importorskip("cv2")

from orca_core.kinematics.transforms import Transform

from visual_calibration import rig_check
from visual_calibration.calibration_object import CalibrationObject
from visual_calibration.camera import Lens, look_at
from visual_calibration.detect import TileDetection
from visual_calibration.rig_calibration import _lens_dict, _rot, rpy_deg
from visual_calibration.rig_config import RigConfig, get_rig_path

SIZE = (3840, 2160)
LENSES = {"a": Lens(2284.0, 2283.9, 1910.0, 1033.0, SIZE, (0.03, -0.05, 0.0002, 0.0004, 0.01)),
          "b": Lens(2290.0, 2291.0, 1925.0, 1041.0, SIZE, (0.04, -0.07, -0.0003, 0.0002, 0.02))}
POSES = {"a": look_at([268.0, 0.0, 249.0], [0.0, 0.0, 246.0], up=(0.0, 1.0, 0.0)),      # 0.6° down: no gimbal lock in rpy
         "b": look_at([0.0, 220.0, 470.0], [0.0, 0.0, 250.0], up=(1.0, 0.0, 0.0))}


def _camera(pose: Transform) -> dict:
    return {"translation": pose.translation.tolist(), "rotation": rpy_deg(pose.rotation).tolist()}


@pytest.fixture
def rig(tmp_path):
    """The rig with both cameras calibrated at LENSES and POSES (its own folder: the checks land there)."""
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference*.yaml"))
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    cfg["cameras"]["b"]["enabled"] = True
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    cal = {"calibrated_at": "2026-11-24T09:00:00", "rotation_session": "20261124-085000",
           "camera_applied_at": "2026-11-24T08:00:00", "rotation_applied_at": "2026-11-24T09:00:00", "lens": _lens_dict(LENSES["a"], 0.3), "camera": _camera(POSES["a"]),
           "cameras": {"b": {"lens": _lens_dict(LENSES["b"], 0.3), "camera": _camera(POSES["b"])}}}
    (path / "calibration.yaml").write_text(yaml.safe_dump(cal, sort_keys=False))
    return RigConfig.load(path=str(path))


def tower_in_rig(yaw: float, shift=(0.0, 0.0), tilt=(0.0, 0.0)) -> Transform:
    """Where the tower stands: turned on the plate, off the axis, leaning a little."""
    return Transform.from_rotation_translation(_rot(np.array([0, 0, yaw])) @ _rot(np.array([*tilt, 0.0])),
                                               np.array([*shift, 0.0]))


def stills(rig, tower: Transform, poses=POSES, noise_px=0.0, rng=None, tiles=None) -> dict:
    """Each camera's tile detections of the tower at `tower`, the cameras at `poses`, the tiles at
    `tiles` (default their CAD seats, as the calibration has no tile poses)."""
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    seats = tiles or {n: t.pose for n, t in obj.tiles.items()}
    out = {}
    for c, pose in poses.items():
        dets = []
        to_cam = pose.inverse() @ tower
        for n, seat in seats.items():
            p = to_cam.apply_to_points(seat.apply_to_points(obj.spec.corners))
            normal = to_cam.rotation @ -seat.rotation[:, 2]
            if (p[:, 2] < 1).any() or normal @ -p.mean(0) / np.linalg.norm(p.mean(0)) < np.cos(np.deg2rad(65)):
                continue
            uv = LENSES[c].project(p)
            ok = np.all((uv > 20) & (uv < np.array(SIZE) - 20), axis=1)
            if ok.sum() >= 6:
                noise = rng.normal(0, noise_px, (int(ok.sum()), 2)) if noise_px else 0.0
                dets.append(TileDetection(n, np.flatnonzero(ok), uv[ok] + noise, 12))
        out[c] = dets
    return out


def moved(pose: Transform, deg=(0.0, 0.0, 0.0), mm=(0.0, 0.0, 0.0)) -> Transform:
    """The camera turned by `deg` and shifted by `mm`, both in its own frame."""
    return pose @ Transform.from_rotation_translation(_rot(np.array(deg, float)), np.array(mm, float))


def test_a_rig_as_calibrated_comes_out_zero_wherever_the_tower_stands(rig):
    for tower in (tower_in_rig(0.0), tower_in_rig(37.0, (4.0, -3.0), (0.8, -0.5)), tower_in_rig(200.0, (-6.0, 2.0))):
        r = rig_check.check(rig, stills(rig, tower))
        assert r["rotation_deg"] < 1e-3 and r["translation_mm"] < 1e-3
        assert all(px < 1e-3 for px in r["reprojection_px"].values()) and set(r["reprojection_px"]) == {"a", "b"}
        assert all(v["corners"] >= rig_check.MIN_CORNERS and v["pnp_px"] < 1e-3 and v["faces"] >= 2 and v["dropped"] == 0
               for v in r["cameras"].values())
    assert r["target"] == "tower" and r["pair"] == ["a", "b"] and r["calibrated_at"] == "2026-11-24T09:00:00"
    assert r["rotation_session"] == "20261124-085000"


def test_the_check_does_not_care_which_seat_the_tower_was_calibrated_on_or_sits_on(rig):
    """The rig calibration done with the tower on seat 0 (26 Nov) or turned 180° (28 Nov 18:34), the
    tower now on any seat: the same numbers. A guard: the check solves the tower's pose from each
    camera in the tower's own frame and never reads calibration.yaml's tower or mounting."""
    base = _calibration(rig)
    seats = ({"tower": {"yaw": 359.291, "yaw_from_mounting": -0.709}, "mounting": {"yaw": 0.0, "side0_stop": 180.0}},
             {"tower": {"yaw": 179.743, "yaw_from_mounting": -0.257}, "mounting": {"yaw": 180.0, "side0_stop": 0.0}})
    b = moved(POSES["b"], (0.2, 0.0, 0.1), (0.5, 0.0, 0.0))
    results = []
    for extra in seats:
        _write(rig, {**base, **extra})
        for yaw in (0.0, 180.0, 90.0):
            r = rig_check.check(rig, stills(rig, tower_in_rig(yaw, (3.0, -2.0)), {**POSES, "b": b}))
            results.append((r["rotation_deg"], r["translation_mm"]))
    assert results[0][0] == pytest.approx(np.linalg.norm([0.2, 0.0, 0.1]), abs=2e-3)
    assert all(x == pytest.approx(results[0], abs=1e-6) for x in results)


@pytest.mark.parametrize("deg, mm", [((0.5, 0.0, 0.0), (0.0, 0.0, 0.0)), ((0.0, 0.0, 0.0), (2.0, -1.0, 0.0)),
                                     ((0.2, -0.3, 0.4), (0.0, 1.5, 3.0))])
def test_camera_b_moved_by_a_known_amount_is_measured(rig, deg, mm):
    tower = tower_in_rig(37.0, (4.0, -3.0), (0.8, -0.5))
    r = rig_check.check(rig, stills(rig, tower, {**POSES, "b": moved(POSES["b"], deg, mm)}))
    want_deg = float(np.linalg.norm(deg))                       # _rot: a rotation vector, deg
    assert r["rotation_deg"] == pytest.approx(want_deg, abs=2e-3)
    assert r["translation_mm"] == pytest.approx(float(np.linalg.norm(mm)), abs=2e-3)
    saved_b_in_a = POSES["a"].inverse() @ POSES["b"]                # B's shift, its own frame -> A's frame
    assert np.allclose(r["translation_delta_mm"], saved_b_in_a.rotation @ np.array(mm, float), atol=2e-3)
    assert r["reprojection_px"]["a"] > 1.0 and r["reprojection_px"]["b"] > 1.0     # the tiles land off
    assert all(v["pnp_px"] < 1e-3 for v in r["cameras"].values())                   # each camera alone is fine
    assert r["thresholds"] == "on" and r["limits"] == rig_check.LIMITS
    assert r["verdict"] == "fail" and r["cause"] == "moved" and r["warnings"]        # every one of these is a real move


def test_noise_keeps_the_numbers_small(rig):
    r = rig_check.check(rig, stills(rig, tower_in_rig(120.0, (2.0, 1.0)), noise_px=0.3, rng=np.random.default_rng(3)))
    assert r["rotation_deg"] < 0.1 and r["translation_mm"] < 1.0
    assert all(0.1 < px < 2.0 for px in r["reprojection_px"].values())
    assert (r["verdict"], r["cause"], r["action"], r["warnings"]) == ("ok", None, None, [])


def test_any_known_target_is_compared_the_same_way(rig):
    """compare_cameras is the target-free part: points on a plate fiducial work as the tower's do."""
    rng = np.random.default_rng(5)
    X = np.column_stack([rng.uniform(-40, 40, 30), rng.uniform(-40, 40, 30), rng.uniform(150, 350, 30)])
    b = moved(POSES["b"], (0.0, 0.0, 0.3))
    sightings = {c: rig_check.Sighting(X, LENSES[c].project(p.inverse().apply_to_points(X)), {})
                 for c, p in (("a", POSES["a"]), ("b", b))}
    r = rig_check.compare_cameras(sightings, LENSES, POSES, ("a", "b"))
    assert r["rotation_deg"] == pytest.approx(0.3, abs=2e-3) and r["translation_mm"] < 0.01


def test_the_check_refuses_without_the_tower_or_the_calibration(rig, tmp_path):
    seen = stills(rig, tower_in_rig(0.0))
    with pytest.raises(rig_check.RigCheckError, match="camera b sees 0 target corners"):
        rig_check.check(rig, {**seen, "b": []})
    with pytest.raises(rig_check.RigCheckError, match="no still from camera b"):
        rig_check.check(rig, {"a": seen["a"]})
    (tmp_path / "v1" / "camera-rig" / "calibration.yaml").write_text("calibrated_at: null\n")
    with pytest.raises(rig_check.RigCheckError, match="camera a is not calibrated"):
        rig_check.check(rig, seen)
    with pytest.raises(rig_check.RigCheckError, match="camera a is not calibrated"):
        rig_check.saved_cameras(rig)                           # what a console asks before the photos


def _numbers(deg=0.05, mm=0.2, a=1.0, b=1.0, pnp_a=0.7, pnp_b=0.7) -> dict:
    return {"rotation_deg": deg, "translation_mm": mm, "reprojection_px": {"a": a, "b": b},
            "cameras": {"a": {"pnp_px": pnp_a}, "b": {"pnp_px": pnp_b}}}


def test_the_limits_are_config_yamls_and_the_code_agrees():
    """config.yaml `checks` carries the check's limits; LIMITS is the same, for a rig that drops them."""
    cfg = yaml.safe_load(open(Path(get_rig_path()) / "config.yaml"))
    assert {k: cfg["checks"][k] for k in rig_check.LIMITS} == rig_check.LIMITS
    assert rig_check.DRIFT_ON is False                         # the hand run's drift: still placeholders


@pytest.mark.parametrize("numbers, verdict, cause", [
    (_numbers(), "ok", None),
    (_numbers(a=3.9, b=3.9), "ok", None),                                  # a healthy rig's worst (3.9 px)
    (_numbers(a=6.5, b=1.4), "ok", None),                                  # one camera's still noise: the mean is 3.95
    (_numbers(a=4.3, b=3.8), "warn", "off"),                               # just over the warn limit (4.0): the mean is 4.05
    (_numbers(a=5.0, b=4.2), "warn", "off"),                               # the calibration no longer fits
    (_numbers(deg=0.9, mm=3.9, a=4.0, b=4.0), "ok", None),                 # at the warn limit (4.0): over it warns, at it not
    (_numbers(a=40.0, b=60.0), "fail", "moved"),                           # a camera 10 mm off
    (_numbers(deg=1.2), "fail", "moved"),
    (_numbers(mm=4.5), "fail", "moved"),
    (_numbers(a=40.0, b=60.0, pnp_b=2.5), "warn", "reseat"),               # a bad photo first: nothing else counts
])
def test_the_verdict_and_its_one_action(numbers, verdict, cause):
    j = rig_check.judge(numbers)
    assert (j["verdict"], j["cause"]) == (verdict, cause)
    assert j["action"] == rig_check.ACTIONS.get(cause) and bool(j["warnings"]) == (verdict != "ok")
    assert j["reprojection_mean_px"] == pytest.approx(sum(numbers["reprojection_px"].values()) / 2, abs=1e-3)


def test_the_verdicts_words():
    off = rig_check.judge(_numbers(a=5.0, b=4.2))
    assert off["warnings"] == ["the tower's tiles land 4.6 px from where the calibration puts them (A 5.0 · B 4.2 px; "
                               "limit 4 px)"]
    assert off["action"] == "Recalibrate the rig."
    moved = rig_check.judge(_numbers(deg=1.5, mm=9.0, a=40.0, b=60.0))
    assert len(moved["warnings"]) == 3 and "limit 15 px" in moved["warnings"][0]
    assert all("relative to each other" in w for w in moved["warnings"][1:])
    assert moved["action"].startswith("A camera moved") and moved["action"].endswith("recalibrate the rig.")
    reseat = rig_check.judge(_numbers(pnp_b=2.5))
    assert reseat["warnings"] == ["camera b's own fit of the tower is 2.5 px (limit 2 px): a tile dirty, blurred or misread"]
    assert reseat["action"].startswith("Re-seat the tower") and "check again" in reseat["action"]
    assert "mounts" in reseat["action"]                        # said again: a camera may have shifted
    # A bad photo alone: the numbers it spoils are not listed beside it.
    assert rig_check.judge(_numbers(mm=9.0, a=40.0, b=60.0, pnp_b=2.5))["warnings"] == reseat["warnings"]


@pytest.mark.parametrize("at, numbers, verdict", [
    # the four checks kept on the Pi's rig, as rig_checks.yaml has them
    ("2026-11-28T18:21:11", _numbers(0.2276, 2.251, 7.319, 8.334, 0.713, 0.735), "warn"),  # 26 Nov solve, the rig rebuilt 28 Nov
    ("2026-11-28T18:34:23", _numbers(0.0435, 0.211, 1.319, 0.797, 0.827, 0.68), "ok"),     # right after its calibration
    ("2026-11-30T09:08:36", _numbers(0.2001, 0.879, 3.505, 2.3, 1.261, 0.515), "ok"),      # 2 days on, cameras untouched
    ("2026-12-04T17:34:53", _numbers(0.0508, 0.152, 0.713, 0.869, 0.514, 0.76), "ok"),     # right after its calibration
])
def test_the_checks_kept_so_far_judged(at, numbers, verdict):
    assert rig_check.judge(numbers)["verdict"] == verdict, at


def test_a_rig_sets_its_own_limits_in_its_rig_yaml(rig, tmp_path):
    path = tmp_path / "v1" / "camera-rig"
    assert rig_check.limits(rig) == rig_check.LIMITS
    (path / "rig.yaml").write_text("checks:\n  rig_check_warn_px: 0.05\n  rig_check_fail_px: 30\n")
    mine = RigConfig.load(path=str(path))
    assert rig_check.limits(mine) == {**rig_check.LIMITS, "rig_check_warn_px": 0.05, "rig_check_fail_px": 30.0}
    r = rig_check.check(mine, stills(mine, tower_in_rig(120.0, (2.0, 1.0)), noise_px=0.3, rng=np.random.default_rng(3)))
    assert (r["verdict"], r["cause"], r["limits"]["rig_check_warn_px"]) == ("warn", "off", 0.05)
    assert "limit 0.05 px" in r["warnings"][0]
    assert rig_check.status_line(mine)["limits"]["rig_check_warn_px"] == 0.05


@pytest.mark.parametrize("local, why", [
    ("checks:\n  rig_check_warn_px: 0\n", "checks.rig_check_warn_px is 0, not a positive number"),
    ("checks:\n  rig_check_pnp_px: -1.0\n", "checks.rig_check_pnp_px is -1.0, not a positive number"),
    ("checks:\n  rig_check_fail_px: 3.0\n", "rig_check_fail_px (3) is below rig_check_warn_px (4)"),
])
def test_a_limit_that_makes_no_sense_is_said_before_the_photos(rig, tmp_path, local, why):
    path = tmp_path / "v1" / "camera-rig"
    (path / "rig.yaml").write_text(local)
    mine = RigConfig.load(path=str(path))
    with pytest.raises(rig_check.RigCheckError, match=re.escape(why)):
        rig_check.limits(mine)
    with pytest.raises(rig_check.RigCheckError, match=re.escape(why)):
        rig_check.check(mine, stills(mine, tower_in_rig(0.0)))
    s = rig_check.status_line(mine)                            # the page still reads: no limits, no verdict
    assert s["limits"] is None and s["thresholds_on"] is False


def test_a_check_kept_before_the_limits_is_judged_on_the_status_line(rig):
    """A check kept with the thresholds off (here the 28 Nov 18:21 numbers): the status line judges
    its numbers with the rig's limits now, and leaves its file as it was."""
    old = {"at": "2026-11-26T08:00:00", "target": "tower", "calibrated_at": "2026-11-24T09:00:00",
           **_numbers(0.2276, 2.251, 7.319, 8.334), "thresholds": "off", "warnings": []}
    rig_check.save(rig, old)
    last = rig_check.status_line(rig)["last_check"]
    assert (last["verdict"], last["cause"], last["judged_later"], last["stale"]) == ("warn", "off", True, False)
    assert last["warnings"] and last["action"] == "Recalibrate the rig." and last["limits"] == rig_check.LIMITS
    assert rig_check.history(rig)[-1]["warnings"] == [] and "verdict" not in rig_check.history(rig)[-1]
    rig_check.save(rig, {"at": "2026-11-26T09:00:00", "thresholds": "off", "warnings": []})   # no numbers at all
    assert "verdict" not in rig_check.status_line(rig)["last_check"]


def test_checks_are_kept_in_the_rigs_folder_and_the_status_line_reads_them(rig):
    s = rig_check.status_line(rig, now=datetime(2026, 11, 26, 9, 0))
    assert s == {"calibrated_at": "2026-11-24T09:00:00", "recalibrate_every_days": 3.5,
                 "due_at": "2026-11-27T21:00:00", "due": False, "last_check": None, "thresholds_on": True,
                 "limits": rig_check.LIMITS}
    assert rig_check.status_line(rig, now=datetime(2026, 11, 27, 21, 0))["due"] is True
    for at in (datetime(2026, 11, 25, 8, 0), datetime(2026, 11, 26, 8, 0)):
        kept = rig_check.save(rig, rig_check.check(rig, stills(rig, tower_in_rig(0.0)), now=at))
    assert kept["detections"] == "rig_checks/2026-11-26T080000.json"
    again = rig_check.check(rig, rig_check.detections_of(rig, kept))       # solved again from what was kept
    assert again["rotation_deg"] < 1e-3 and again["cameras"]["a"]["corners"] == kept["cameras"]["a"]["corners"]
    assert "uv" not in open(rig.own_file(rig_check.CHECKS_FILE)).read()   # the yaml stays small
    assert [c["at"] for c in rig_check.history(rig)] == ["2026-11-25T08:00:00", "2026-11-26T08:00:00"]
    assert rig_check.status_line(rig)["last_check"]["at"] == "2026-11-26T08:00:00"
    assert rig_check.status_line(rig)["last_check"]["stale"] is False
    assert (tmp := rig.own_file(rig_check.CHECKS_FILE)).startswith(rig.path) and yaml.safe_load(open(tmp))


def test_never_calibrated_is_due_and_the_period_is_the_rigs(rig, tmp_path):
    path = tmp_path / "v1" / "camera-rig"
    (path / "calibration.yaml").write_text("calibrated_at: null\n")
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    assert cfg["recalibrate_every_days"] == 3.5
    cfg["recalibrate_every_days"] = 7
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    s = rig_check.status_line(RigConfig.load(path=str(path)))
    assert s["due"] is True and s["calibrated_at"] is None and s["recalibrate_every_days"] == 7.0


def _calibration(rig) -> dict:
    return yaml.safe_load(open(rig.calibration_path))


def _write(rig, cal) -> None:
    with open(rig.calibration_path, "w") as f:
        yaml.safe_dump(cal, f, sort_keys=False)


def test_a_lens_applied_on_top_neither_moves_the_due_day_nor_passes_the_check(rig):
    """1a applied after the 1b: calibrated_at moves (session.apply), the due day stays the 1b's,
    the last check is stale (its numbers were against the calibration before), and the check
    refuses until the rotation is calibrated again with the new lens."""
    rig_check.save(rig, rig_check.check(rig, stills(rig, tower_in_rig(0.0))))
    cal = _calibration(rig)
    _write(rig, {**cal, "calibrated_at": "2026-11-26T12:00:00", "camera_applied_at": "2026-11-26T12:00:00"})
    s = rig_check.status_line(rig, now=datetime(2026, 11, 26, 13, 0))
    assert (s["calibrated_at"], s["due_at"]) == ("2026-11-24T09:00:00", "2026-11-27T21:00:00")
    assert s["last_check"]["stale"] is True
    with pytest.raises(rig_check.RigCheckError, match=r"calibrate the rotation \(1b\) again after a new lens"):
        rig_check.saved_cameras(rig)
    _write(rig, {**cal, "calibrated_at": "2026-11-26T14:00:00", "rotation_applied_at": "2026-11-26T14:00:00",
                 "camera_applied_at": "2026-11-26T12:00:00"})
    s = rig_check.status_line(rig, now=datetime(2026, 11, 26, 15, 0))
    assert s["due_at"] == "2026-11-30T02:00:00" and s["last_check"]["stale"] is True
    rig_check.saved_cameras(rig)                                  # poses newer than the lens: fine


def test_a_calibration_from_before_the_apply_dates(rig):
    """Without rotation_applied_at: the rotation session's solve, else calibrated_at (no lens
    applied since); none without a rotation step."""
    cal = {k: v for k, v in _calibration(rig).items() if not k.endswith("_applied_at")}
    _write(rig, cal)
    assert rig_check.status_line(rig)["calibrated_at"] == "2026-11-24T09:00:00"
    session = Path(rig.own_file("sessions")) / cal["rotation_session"]
    session.mkdir(parents=True)
    (session / "result.yaml").write_text("calibrated_at: '2026-11-24T08:50:00'\n")
    assert rig_check.status_line(rig)["calibrated_at"] == "2026-11-24T08:50:00"
    _write(rig, {k: v for k, v in cal.items() if k != "rotation_session"})
    assert rig_check.status_line(rig)["calibrated_at"] is None and rig_check.status_line(rig)["due"] is True


def _apply(rig, tmp_path, step: str, solved: str):
    """Apply a solved `step` session to `rig`, as the console does."""
    from visual_calibration.session import Session
    s = Session.create(tmp_path / f"sessions{len(list(tmp_path.glob('sessions*')))}", step)   # ids are by the second
    with pytest.MonkeyPatch.context() as m:
        m.setattr(Session, "rig", property(lambda self: rig))
        m.setattr(Session, "result", lambda self: {"calibrated_at": solved})
        s.apply()


def test_a_legacy_rig_refuses_once_a_lens_is_applied_on_its_old_poses(rig, tmp_path):
    """A calibration.yaml from before the apply dates (rotation_session, calibrated_at only): its
    next 1a apply moves calibrated_at, yet the poses keep their date (from the rotation session's
    result) and the check refuses; without that result too."""
    cal = {k: v for k, v in _calibration(rig).items() if not k.endswith("_applied_at")}
    _write(rig, cal)
    session = Path(rig.own_file("sessions")) / cal["rotation_session"]
    session.mkdir(parents=True)
    (session / "result.yaml").write_text("calibrated_at: '2026-11-24T08:50:00'\n")
    rig_check.saved_cameras(rig)                                       # untouched since: fine
    _apply(rig, tmp_path, "camera", "2026-11-26T10:00:00")
    s = rig_check.status_line(rig, now=datetime(2026, 11, 26, 11, 0))
    assert s["calibrated_at"] == "2026-11-24T08:50:00" and s["due"] is False
    with pytest.raises(rig_check.RigCheckError, match="applied after the camera poses"):
        rig_check.saved_cameras(rig)
    (session / "result.yaml").unlink()                                 # no date for the poses at all
    with pytest.raises(rig_check.RigCheckError, match="applied after the camera poses"):
        rig_check.saved_cameras(rig)


def test_the_order_of_the_applies_decides_not_the_solve_times(rig, tmp_path):
    """1a solved, 1b solved from it, the 1b applied, then the 1a: the 1a's unrefined lens now sits
    beside the 1b's poses, refused; the 1b applied again puts it right, the due day from it."""
    _apply(rig, tmp_path, "rotation", "2026-11-26T09:00:00")
    rig_check.saved_cameras(rig)
    _apply(rig, tmp_path, "camera", "2026-11-26T08:00:00")              # solved earlier, applied later
    with pytest.raises(rig_check.RigCheckError, match=r"calibrate the rotation \(1b\) again after a new lens"):
        rig_check.saved_cameras(rig)
    _apply(rig, tmp_path, "rotation", "2026-11-26T09:00:00")
    rig_check.saved_cameras(rig)
    cal = _calibration(rig)
    assert cal["camera_applied_at"] < cal["rotation_applied_at"]
    assert rig_check.status_line(rig)["calibrated_at"] == \
        datetime.fromisoformat(cal["rotation_applied_at"]).isoformat(timespec="seconds")


def test_apply_dates_each_step_when_it_goes_into_force(rig, tmp_path):
    before = datetime.now()
    _apply(rig, tmp_path, "camera", "2026-11-26T10:00:00")
    cal = _calibration(rig)
    assert before <= datetime.fromisoformat(cal["camera_applied_at"]) <= datetime.now()
    assert cal["calibrated_at"] == "2026-11-26T10:00:00" and cal["rotation_applied_at"] == "2026-11-24T09:00:00"


def test_each_camera_must_see_two_faces(rig):
    """One tile (one plane) leaves a camera's tower pose ambiguous: refused, saying what to do."""
    seen = stills(rig, tower_in_rig(90.0))
    one = sorted(seen["a"], key=lambda d: -len(d.ids))[0]
    with pytest.raises(rig_check.RigCheckError, match=f"camera a sees 1 face of the tower \\({one.tile}\\): turn the "
                       "tower so each camera sees two faces"):
        rig_check.check(rig, {**seen, "a": [one]})


def test_a_misread_corner_is_dropped(rig):
    seen = stills(rig, tower_in_rig(37.0, (4.0, -3.0)))
    d = seen["a"][0]
    uv = d.uv.copy()
    uv[:3] += 30.0                                                  # three corners read 30 px off
    seen["a"] = [TileDetection(d.tile, d.ids, uv, d.markers), *seen["a"][1:]]
    r = rig_check.check(rig, seen)
    assert r["cameras"]["a"]["dropped"] == 3 and r["cameras"]["b"]["dropped"] == 0
    assert r["rotation_deg"] < 1e-3 and r["translation_mm"] < 1e-3 and max(r["reprojection_px"].values()) < 1e-3


def test_the_solved_tile_poses_are_the_ones_used(rig):
    """calibration.yaml's tile_poses (1a) differ from the CAD seats: stills of the tower as built
    come out zero against them, and off against the CAD seats."""
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    rng = np.random.default_rng(11)
    built = {n: t.pose if n == obj.reference else
             t.pose @ Transform.from_rotation_translation(_rot(rng.normal(0, 0.5, 3)), rng.normal(0, 0.5, 3))
             for n, t in obj.tiles.items()}
    seen = stills(rig, tower_in_rig(140.0, (3.0, 1.0)), tiles=built)
    cad = rig_check.check(rig, seen)
    cal = _calibration(rig)
    cal["tile_poses"] = {n: {"corner": p.translation.tolist(), "rpy": rpy_deg(p.rotation).tolist()} for n, p in built.items()}
    _write(rig, cal)
    r = rig_check.check(rig, seen)
    assert r["rotation_deg"] < 1e-3 and r["translation_mm"] < 1e-3 and max(r["reprojection_px"].values()) < 1e-2
    assert max(cad["reprojection_px"].values()) > 10 * max(r["reprojection_px"].values())


def test_frames_of_another_size_than_the_lens_are_refused(rig):
    class Detector:
        def detect(self, img):
            raise AssertionError("not reached")
    frames = {"a": np.zeros((2160, 3840), np.uint8), "b": np.zeros((1080, 1920), np.uint8)}
    with pytest.raises(rig_check.RigCheckError, match="camera b sends 1920x1080 frames, its lens was calibrated at 3840x2160"):
        rig_check.check_frames(rig, frames, Detector())


def test_a_calibration_date_with_a_zone_is_read_as_local_time(rig):
    from datetime import timezone
    cal = _calibration(rig)
    _write(rig, {**cal, "rotation_applied_at": "2026-11-24T09:00:00+00:00"})
    local = datetime(2026, 11, 24, 9, 0, tzinfo=timezone.utc).astimezone().replace(tzinfo=None)
    s = rig_check.status_line(rig)
    assert s["calibrated_at"] == local.isoformat(timespec="seconds")
    _write(rig, {**cal, "rotation_applied_at": datetime(2026, 11, 24, 9, 0, tzinfo=timezone.utc)})   # YAML's own
    assert rig_check.status_line(rig)["calibrated_at"] == local.isoformat(timespec="seconds")
    _write(rig, {**cal, "rotation_applied_at": "not a date"})
    assert rig_check.status_line(rig)["calibrated_at"] is None
