"""Tile detection: a stray second copy of a marker id must not cost the tile."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from visual_calibration.calibration_object import CalibrationObject
from visual_calibration.detect import TileDetector
from visual_calibration.rig_config import RigConfig


def test_a_false_duplicate_marker_keeps_the_tile():
    obj = CalibrationObject.from_config(RigConfig.load().raw["calibration_object"])
    name = sorted(obj.tiles)[0]
    t, s = obj.tiles[name], obj.spec
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, s.dictionary))
    board = cv2.aruco.CharucoBoard(s.squares, s.square_size, s.marker_size, dictionary, t.marker_ids(s))
    tile = board.generateImage((700, 700), marginSize=40)
    img = np.full((900, 1600), 255, np.uint8)
    img[100:800, 100:800] = tile
    clean = {d.tile: len(d.ids) for d in TileDetector(obj).detect(img)}
    assert clean == {name: 16}

    stray = cv2.aruco.generateImageMarker(dictionary, int(t.first_marker + 5), 110)
    img[400:510, 1200:1310] = np.pad(stray, 0)                   # the same id again, far from the tile
    dets = TileDetector(obj).detect(img)
    assert {d.tile: len(d.ids) for d in dets} == {name: 16}


def test_opencv_index_follows_the_serial_not_the_plug_order():
    from visual_calibration.uvc import CameraSettingsError, camera_index, opencv_index, unique_id

    devs = [{"name": "Logitech BRIO", "vendor": 1133, "product": 2142, "serial": "AAA", "location": 0x03130000},
            {"name": "Logitech BRIO", "vendor": 1133, "product": 2142, "serial": "BBB", "location": 0x03110000}]
    av = ["6C707041-05AC-0011-0002-000000000001", unique_id(devs[0]), unique_id(devs[1])]
    device = {"vendor": 1133, "product": 2142}
    assert opencv_index({**device, "serial": "BBB"}, devices=devs, av_ids=av) == 0      # sorted unique ids
    assert opencv_index({**device, "serial": "AAA"}, devices=devs, av_ids=av) == 1
    assert camera_index({"index": "auto", "uvc": {"device": {**device, "serial": "AAA"}}}, devices=devs, av_ids=av) == 1
    assert camera_index({"index": 3, "uvc": {"device": {**device, "serial": "AAA"}}}) == 3
    with pytest.raises(CameraSettingsError, match="not a video device"):
        opencv_index({**device, "serial": "AAA"}, devices=devs, av_ids=av[:1])
    with pytest.raises(CameraSettingsError, match="0 USB cameras"):
        opencv_index({**device, "serial": "CCC"}, devices=devs, av_ids=av)


def test_uvcc_is_told_the_bus_and_port_of_the_serial():
    """Two same-model cameras on two buses both sit at USB address 1: uvcc gets a bus filter."""
    from visual_calibration.uvc import BUS_FILTER, Uvcc, location_path

    assert location_path(0x01100000) == (1, [1]) and location_path(0x00143000) == (0, [1, 4, 3])
    devs = [{"name": "Logitech BRIO", "vendor": 1133, "product": 2142, "serial": "AAA", "location": 0x00100000, "address": 1},
            {"name": "Logitech BRIO", "vendor": 1133, "product": 2142, "serial": "BBB", "location": 0x01100000, "address": 1}]
    seen = []

    class P:
        returncode, stdout, stderr = 0, "{}", ""

    run = lambda cmd, **kw: (seen.append(kw.get("env") or {}), P())[1]
    Uvcc.from_config({"device": {"vendor": 1133, "product": 2142, "serial": "BBB"}}, run=run, devices=lambda: devs).export()
    env = seen[-1]
    assert env["ORCA_UVC_BUS"] == "1" and env["ORCA_UVC_PORTS"] == "1" and BUS_FILTER in env["NODE_OPTIONS"]


def test_tune_focus_balances_the_tiles():
    """Tile X is sharpest at 40, tile Y at 60: the best balance is in between, set from below."""
    from types import SimpleNamespace

    from visual_calibration import uvc
    from visual_calibration.detect import TileDetection

    peaks = {"tile_x": 40, "tile_y": 60}
    state, sets = {"focus": 0}, []

    class Cam:
        def set(self, k, v):
            sets.append((k, v))
            if k == "absolute_focus":
                state["focus"] = v

    def stats(gray, dets, obj, letters=None):
        f = state["focus"]
        return {"tiles": {t: {"sharpness": 1000.0 / (1 + ((f - p) / 8.0) ** 2), "corners": 16} for t, p in peaks.items()}}

    det = SimpleNamespace(obj=None, detect=lambda g: [TileDetection(t, np.arange(16), np.zeros((16, 2)), 12) for t in peaks])
    orig = uvc.frame_stats
    uvc.frame_stats = stats
    try:
        r = uvc.tune_focus(Cam(), lambda: np.zeros((4, 4), np.uint8), det, range(20, 81, 5), sleep=lambda s: None)
    finally:
        uvc.frame_stats = orig
    assert r["focus"] == 50 and r["tiles"] == ["tile_x", "tile_y"]
    assert sets[-2:] == [("absolute_focus", 30), ("absolute_focus", 50)]        # approached from below
