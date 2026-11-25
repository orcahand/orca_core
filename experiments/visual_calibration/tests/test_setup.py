"""The one-time rig setup (visual_calibration.setup): USB, identify, placement, exposure,
turntable, and the rig's local.yaml. Serials are placeholders."""
import shutil
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

pytest.importorskip("cv2")

from visual_calibration import setup
from visual_calibration.calibration_object import CalibrationObject
from visual_calibration.camera import look_at, nominal_lens
from visual_calibration.detect import TileDetection
from visual_calibration.rig_calibration import _rz
from visual_calibration.rig_config import RigConfig, get_rig_path
from visual_calibration.uvc import unique_id

SIZE = (1920, 1080)
UP = {"a": (0.0, 1.0, 0.0), "b": (1.0, 0.0, 0.0)}


@pytest.fixture
def rig(tmp_path):
    """The rig as committed: no local.yaml, serials unset."""
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference*.yaml", "local.yaml", "calibration.yaml"))
    return RigConfig.load(path=str(path))


def _usb(serial, location, gbps):
    return {"name": "Logitech BRIO", "vendor": 1133, "product": 2142, "serial": serial, "location": location,
            "address": 1, "link_bps": gbps * 1e9}


def test_usb_flags_a_usb2_cable_and_unassigned_cameras(rig):
    devs = [_usb("AAA", 0x00100000, 0.48), _usb("BBB", 0x01100000, 5.0)]
    found = setup.cameras_on_usb(rig, devs, [unique_id(d) for d in devs])
    assert [(c["serial"], c["usb3"], c["opencv_index"], c["camera"]) for c in found] == \
        [("AAA", False, 0, None), ("BBB", True, 1, None)]
    codes = [w["code"] for w in setup.usb_warnings(rig, found)]
    assert codes == ["usb2_link", "cameras_unassigned"]
    rig.save_local({"cameras": {"a": {"uvc": {"device": {"serial": "AAA"}}}, "b": {"uvc": {"device": {"serial": "CCC"}}}}})
    rig = RigConfig.load(path=rig.path)
    found = setup.cameras_on_usb(rig, devs, [unique_id(d) for d in devs])
    assert [c["camera"] for c in found] == ["a", None]
    assert "camera_missing" in [w["code"] for w in setup.usb_warnings(rig, found)]


def _view(rig, obj, cam, eye=None, tilt_extra=0.0, plate=30.0):
    """Tile detections of the tower turned `plate` degrees, seen from the mount (or `eye`)."""
    n = rig.nominal_of(cam)
    p, t = np.array(eye or n["position"], float), np.array(n["look_at"], float)
    t[2] -= np.tan(np.radians(tilt_extra)) * np.linalg.norm(t[:2] - p[:2])
    pose, lens = look_at(p, t, up=UP[cam]), nominal_lens(SIZE, float(rig.cameras[cam]["diagonal_fov_deg"]))
    Rz = _rz(np.array([plate]))[0]
    dets = []
    for name, tile in obj.tiles.items():
        X = obj.spec.corners
        Xw = (Rz @ tile.pose.apply_to_points(X).T).T
        normal = Rz @ -tile.pose.rotation[:, 2]
        if normal @ (p - Xw.mean(0)) / np.linalg.norm(p - Xw.mean(0)) < np.cos(np.radians(60)):
            continue
        uv = lens.project(pose.inverse().apply_to_points(Xw))
        ok = np.all((uv > 10) & (uv < np.array(SIZE) - 10), axis=1)
        if ok.sum() >= 8:
            dets.append(TileDetection(name, np.flatnonzero(ok), uv[ok], 12))
    return dets


def test_identify_tells_the_cameras_apart_and_placement_says_what_to_move(rig):
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    fov = float(rig.cameras["a"]["diagonal_fov_deg"])
    pa = setup.single_view_pose(obj, _view(rig, obj, "a"), SIZE, fov)
    pb = setup.single_view_pose(obj, _view(rig, obj, "b"), SIZE, fov)
    assert abs(pa["radius_mm"] - setup.nominal_view(rig, "a")["radius_mm"]) < 1.0 and abs(pb["tilt_down_deg"] - 45.0) < 0.3
    r = setup.identify(rig, {"SER_B": pb, "SER_A": pa, "SER_X": None})
    assert r["assignment"] == {"a": "SER_A", "b": "SER_B"} and r["confident"] and r["unseen"] == ["SER_X"]

    good = setup.placement(rig, "a", pa)
    assert good["ok"] and not good["advice"] and "lock it now" in good["lock"].lower()
    n = rig.nominal_of("a")["position"]
    off = setup.single_view_pose(obj, _view(rig, obj, "a", eye=[n[0] + 10, 0.0, n[2] + 10], tilt_extra=5.0), SIZE, fov)
    bad = setup.placement(rig, "a", off)
    assert not bad["ok"] and bad["lock"] is None
    text = " ".join(bad["advice"])
    assert "rail slider: 1 hole toward the axis" in text and "mount.distance: 270" in text
    assert "mast: 1 hole down" in text and "tilt:" in text and "up" in text


def test_exposure_takes_the_shortest_flicker_period_that_lights_the_tiles():
    state, sets = {"e": 0}, []

    class Cam:
        def set(self, k, v):
            sets.append((k, v))
            if k == "absolute_exposure_time":
                state["e"] = v

    det = SimpleNamespace(obj=None, detect=lambda g: [])
    orig = setup.frame_stats
    setup.frame_stats = lambda g, d, o, letters=None: {
        "brightness": 0.3 * state["e"], "clipped": 0.0 if state["e"] < 300 else 0.01, "tiles": {"x": {"corners": 16}}}
    try:
        r = setup.tune_exposure(Cam(), lambda: np.zeros((4, 4), np.uint8), det, 1, sleep=lambda s: None)
        assert r["exposure"] == 200 and not r["dim"]                    # 100 -> 30, 200 -> 60
        r = setup.tune_exposure(Cam(), lambda: np.zeros((4, 4), np.uint8), det, 2, sleep=lambda s: None)
        assert r["exposure"] == 249                                     # 60 Hz: whole 8.3 ms periods
    finally:
        setup.frame_stats = orig
    assert ("auto_exposure_mode", 1) in sets and ("gain", 0) in sets


def test_turntable_calibration_of_another_motor_is_an_error(rig, tmp_path):
    bus = SimpleNamespace(port="/dev/cu.usbmodemXXXX", usb_serial="0123456789ABCDEF", motor_id=1, model="XC330-T288-T",
                          baudrate=57600)
    (tmp_path / "v1" / "camera-rig" / "turntable_calibration.yaml").write_text(yaml.safe_dump(
        {"zero_in_turn_deg": 10.0, "board": {"usb_serial": "FEDCBA9876543210"}, "motor": {"id": 17}}))
    s = setup.turntable_status(rig, bus)
    assert s["calibrated"] and not s["mine"] and s["warnings"][0]["code"] == "turntable_other_motor"
    (tmp_path / "v1" / "camera-rig" / "turntable_calibration.yaml").write_text(yaml.safe_dump(
        {"zero_in_turn_deg": 10.0, "board": {"usb_serial": "0123456789ABCDEF"}, "motor": {"id": 1}}))
    assert setup.turntable_status(rig, bus)["mine"] and not setup.turntable_status(rig, bus)["warnings"]


def test_local_yaml_lays_this_rigs_values_over_the_config(rig):
    assert rig.cameras["a"]["uvc"]["device"]["serial"] is None
    rig.save_local({"cameras": {"a": {"uvc": {"device": {"serial": "AAA"}, "absolute_focus": 40}}}})
    rig.save_local({"cameras": {"b": {"uvc": {"absolute_focus": 20}}}})
    r = RigConfig.load(path=rig.path)
    assert r.cameras["a"]["uvc"]["device"] == {"vendor": 1133, "product": 2142, "serial": "AAA"}
    assert r.cameras["a"]["uvc"]["absolute_focus"] == 40 and r.cameras["b"]["uvc"]["absolute_focus"] == 20
    assert r.raw["camera"]["uvc"]["absolute_focus"] == 40          # the single-camera view follows
    assert yaml.safe_load(open(f"{r.path}/config.yaml"))["cameras"]["a"]["uvc"]["device"]["serial"] is None
