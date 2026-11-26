"""Focus and exposure tuning (visual_calibration.camera_tune) on a simulated camera: a rendered tile,
blurred away from its true focus (with the lens' hysteresis), brightened with the exposure."""
import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from visual_calibration import camera_tune
from visual_calibration.calibration_object import CalibrationObject
from visual_calibration.detect import TileDetector
from visual_calibration.rig_config import RigConfig

HYSTERESIS = 6                                  # coming down onto a focus value lands this much higher


def page() -> np.ndarray:
    """tile_r0_s0's ChArUco face on a white page, the whites at 1.0."""
    board = cv2.aruco.CharucoBoard((5, 5), 14.0, 10.5, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250),
                                   np.arange(0, 12))
    img = np.full((900, 1200), 255, np.uint8)
    img[100:800, 250:950] = board.generateImage((700, 700), marginSize=0)
    return img.astype(float) / 255.0


class Camera:
    """focus: blur grows with the distance from `sharp`; exposure: whites at `gain` * exposure."""

    def __init__(self, sharp=21, gain=240 / 300, focus=60, exposure=100, noise=2.0):
        self.base, self.sharp, self.gain, self.noise = page(), sharp, gain, noise
        self.state = {"absolute_focus": focus, "absolute_exposure_time": exposure}
        self.lens = focus                       # where the lens really is
        self.sets: list = []
        self.rng = np.random.default_rng(0)

    def set(self, control, value):
        self.sets.append((control, value))
        if control == "absolute_focus":
            self.lens = value if value >= self.state[control] else value + HYSTERESIS
        self.state[control] = value

    def grab(self, after):
        sigma = 0.08 * abs(self.lens - self.sharp)
        img = cv2.GaussianBlur(self.base, (0, 0), sigma) if sigma > 0 else self.base
        img = img * self.gain * self.state["absolute_exposure_time"] + self.rng.normal(0, self.noise, img.shape)
        return cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)


@pytest.fixture
def detector():
    return TileDetector(CalibrationObject.from_config(RigConfig.load().raw["calibration_object"]))


@pytest.fixture(autouse=True)
def no_settling(monkeypatch):
    monkeypatch.setattr(camera_tune, "SETTLE_S", 0.0)


def test_focus_finds_the_sharpest_tower_coming_from_below(detector):
    cam = Camera(sharp=21, focus=60)
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1})
    assert abs(r["absolute_focus"] - 21) <= 2 and r["was"]["absolute_focus"] is None
    assert cam.lens == r["absolute_focus"], "left at the tuned focus, reached from below"
    focus_sets = [v for k, v in cam.sets if k == "absolute_focus"]
    assert len(focus_sets) <= 16, "bounded"
    scored = r["focus"]["scores"]
    assert max(scored, key=scored.get) == r["absolute_focus"] and min(scored) == 0 and max(scored) >= 120
    cam = Camera(sharp=70, focus=21)
    assert abs(camera_tune.tune(cam, cam.grab, detector, {})["absolute_focus"] - 70) <= 2


def board(first: int, px: int) -> np.ndarray:
    b = cv2.aruco.CharucoBoard((5, 5), 14.0, 10.5, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250),
                               np.arange(first, first + 12))
    return b.generateImage((px, px), marginSize=0).astype(float) / 255.0


class TwoTiles(Camera):
    """A near tile (big, full contrast, sharp at `near`) and a far one (small, `contrast`, sharp at `far`)."""

    def __init__(self, near=30, far=70, contrast=0.5, focus=60):
        super().__init__(focus=focus, exposure=300, noise=2.0)
        self.near, self.far, self.contrast = near, far, contrast
        self.tiles = ((board(0, 640), near, (130, 60), 1.0), (board(24, 300), far, (300, 900), contrast))

    def grab(self, after):
        img = np.ones((900, 1300))
        for tile, sharp, (y, x), k in self.tiles:
            sigma = 0.04 * abs(self.lens - sharp)
            t = cv2.GaussianBlur(tile, (0, 0), sigma) if sigma > 0 else tile
            img[y:y + t.shape[0], x:x + t.shape[1]] = 1 - k * (1 - t)
        img = img * 240 + self.rng.normal(0, self.noise, img.shape)
        return cv2.cvtColor(np.clip(img, 0, 255).astype(np.uint8), cv2.COLOR_GRAY2BGR)


def corners(detector, cam, focus):
    cam.set("absolute_focus", 0)
    cam.set("absolute_focus", focus)
    return sum(len(d.ids) for d in detector.detect(cam.grab(0)))


def test_focus_sharpens_the_far_tile_too_not_just_the_near_one(detector):
    """Review 26 Nov: one sharpness number over every tile went by the near tile (bigger, finer)
    and left the far one blurred; each tile is scored in its own range, the worst one maximised."""
    cam = TwoTiles()
    mask = camera_tune.tile_mask(cam.grab(0).shape, detector.detect(cam.grab(0)), detector.obj)
    overall = {}
    for v in range(0, 121, 4):
        cam.set("absolute_focus", 0)
        cam.set("absolute_focus", v)
        overall[v] = camera_tune.sharpness(cv2.cvtColor(cam.grab(0), cv2.COLOR_BGR2GRAY), mask)
    one_number = max(overall, key=overall.get)
    assert abs(one_number - 30) <= 4 and corners(detector, TwoTiles(), one_number) < 32, "the near tile's focus"
    cam = TwoTiles()
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1})
    assert 40 <= r["absolute_focus"] <= 60 and r["focus"]["ok"]
    assert corners(detector, TwoTiles(), r["absolute_focus"]) == 32, "both tiles found"
    assert all(len(v) == 2 for v in r["focus"]["tiles"].values()), "both tiles scored"


def test_a_tuned_focus_finding_fewer_corners_than_the_config_s_is_not_kept(detector):
    cam = TwoTiles()

    class OnlyAt55:                                    # the far tile found at config.yaml's focus only
        obj = detector.obj

        def detect(self, img):
            dets = detector.detect(img)
            return dets if cam.lens == 55 else [d for d in dets if d.tile != "tile_r0_s2"]
    r = camera_tune.tune(cam, cam.grab, OnlyAt55(), {"power_line_frequency": 1, "absolute_focus": 55})
    assert r["absolute_focus"] == 55 and cam.lens == 55 and not r["focus"]["ok"]
    assert r["focus"]["corners"]["tuned"] < r["focus"]["corners"]["config"] and "kept 55" in r["focus"]["why"]
    cam = TwoTiles()
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_focus": 21})
    assert r["absolute_focus"] != 21 and r["focus"]["ok"] and cam.lens == r["absolute_focus"]
    assert r["focus"]["corners"]["tuned"] >= r["focus"]["corners"]["config"]


def test_exposure_is_flicker_safe_bright_and_unclipped(detector):
    assert camera_tune.exposure_candidates(1) == [100, 200, 300]            # 50 Hz: 10 ms steps, one frame at most
    assert camera_tune.exposure_candidates(2) == [83, 167, 250, 333]       # 60 Hz
    cam = Camera(sharp=60, gain=240 / 300)                                 # 300 (30 ms): whites ~240
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1})
    assert r["absolute_exposure_time"] == 300 and r["exposure"]["ok"]
    assert cam.state["absolute_exposure_time"] == 300 and ("gain", 0) not in cam.sets and \
        all(k in ("absolute_focus", "absolute_exposure_time") for k, _ in cam.sets), "nothing else is touched"
    t = r["exposure"]["tried"]
    assert t[100]["white"] < t[200]["white"] < t[300]["white"] < camera_tune.CLIP_LEVEL
    cam = Camera(sharp=60, gain=240 / 200)                                 # 300 clips the whites: 200 it is
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1})
    assert r["absolute_exposure_time"] == 200 and r["exposure"]["tried"][300]["clipped"] > camera_tune.MAX_CLIPPED


class Jitter:
    """The tile detector, losing `drop` corners every other frame (as the real one does now and then)."""

    def __init__(self, detector, drop):
        self.detector, self.obj, self.drop, self.calls = detector, detector.obj, drop, 0

    def detect(self, img):
        from dataclasses import replace
        self.calls += 1
        dets = self.detector.detect(img)
        if self.calls % 2 or not dets:
            return dets
        d = dets[0]
        return [replace(d, ids=d.ids[:-self.drop], uv=d.uv[:-self.drop]), *dets[1:]]


def test_exposure_never_takes_a_clipped_one_when_the_corner_count_jitters(detector):
    """Review 26 Nov: a detector losing a corner now and then had no exposure "stable", and the
    tuner then took the most corners, clipped or not (300, 8% of the tile pixels clipped)."""
    cam = Camera(sharp=60, gain=240 / 200)                                 # 300 clips the whites
    r = camera_tune.tune(cam, cam.grab, Jitter(detector, 1), {"power_line_frequency": 1})
    assert r["absolute_exposure_time"] == 200 and r["exposure"]["ok"], "a corner's jitter is still stable"
    cam = Camera(sharp=60, gain=240 / 200)
    r = camera_tune.tune(cam, cam.grab, Jitter(detector, 6), {"power_line_frequency": 1})
    assert r["absolute_exposure_time"] == 200 and not r["exposure"]["ok"] and "unclipped" in r["exposure"]["why"]
    assert r["exposure"]["tried"][300]["clipped"] > camera_tune.MAX_CLIPPED
    cam = Camera(sharp=60, gain=4.0)                                       # every exposure clips
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_exposure_time": 100})
    assert r["absolute_exposure_time"] == 100 and not r["exposure"]["ok"]
    assert "config.yaml's 100" in r["exposure"]["why"]
    assert cam.state["absolute_exposure_time"] == 100


def test_no_tower_in_view_is_refused_before_anything_is_set(detector):
    cam = Camera()
    cam.base = np.ones_like(cam.base)
    with pytest.raises(camera_tune.TuneError, match="tile corners"):
        camera_tune.tune(cam, cam.grab, detector, {})
    assert cam.sets == []


def test_corners_without_a_placeable_tile_are_refused_not_a_numpy_error(detector, monkeypatch):
    cam = Camera()
    monkeypatch.setattr(camera_tune, "tile_masks", lambda *a: [])   # no homography from any tile
    with pytest.raises(camera_tune.TuneError, match="no tile's pattern could be placed"):
        camera_tune.tune(cam, cam.grab, detector, {})
    assert cam.sets == []


def test_a_stop_ends_the_tuning(detector):
    cam = Camera()

    def check():
        if len(cam.sets) > 3:
            raise RuntimeError("stopped")
    with pytest.raises(RuntimeError, match="stopped"):
        camera_tune.tune(cam, cam.grab, detector, {}, check=check)
    assert len(cam.sets) <= 5


def test_the_rig_s_cameras_tune_only_once_identified_and_mock_ones_say_there_is_nothing(detector):
    from visual_calibration.rig_cameras import CameraIdentityError, RigCameras
    cams = RigCameras(RigConfig.load(), mock=True)
    with pytest.raises(CameraIdentityError, match="preflight"):
        cams.tune(detector)
    cams.preflight()
    assert cams.tune(detector) == {c: {"tuned": False, "why": "mock cameras have no controls"} for c in cams.names}
    cams.unverify()
    assert not cams.ok, "the next still needs a preflight (the controls set again)"
