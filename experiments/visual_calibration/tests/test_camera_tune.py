"""Focus tuning (visual_calibration.camera_tune) on a simulated camera: a rendered tile, blurred away
from its true focus (with the lens' hysteresis), brightened with the exposure (fixed, never tuned)."""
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


def test_the_exposure_is_the_rig_design_s_never_tuned(detector):
    """28 Nov: tuned on the tower's white tiles the exposure came out at 100 (10 ms), where the most
    corners were, and the hand photos were half as bright; the rig design's 300 is kept, whatever
    the tower would pick (100 finds the most corners here, 300 clips its whites)."""
    design = RigConfig.load().cameras["a"]["uvc"]["absolute_exposure_time"]
    assert design == 300 == RigConfig.load().cameras["b"]["uvc"]["absolute_exposure_time"]
    for gain in (240 / 300, 240 / 100):                                    # 300 unclipped, then clipped
        cam = Camera(sharp=60, gain=gain, exposure=300)
        r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_exposure_time": 300})
        assert r["absolute_exposure_time"] == 300 and cam.state["absolute_exposure_time"] == 300
        assert r["exposure"] == {"fixed": True, "ok": True, "why": None, "value": 300}
        assert all(k == "absolute_focus" for k, _ in cam.sets), "only the focus is set"
    cam = Camera(sharp=60)
    r = camera_tune.tune(cam, cam.grab, detector, {})
    assert r["absolute_exposure_time"] is None and r["exposure"]["fixed"] and r["was"] == {"absolute_focus": None}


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


class SteppedCamera(Camera):
    """A camera on V4L2: the driver holds the focus on 5s (uvc.held asks it, as V4l2Controls.held)."""

    def held(self, want):
        return {k: (5 * ((int(v) + 2) // 5) if k == "absolute_focus" else v) for k, v in want.items()}


def test_only_focus_values_the_camera_holds_are_tried_or_written(detector):
    """3 Dec: the tuner wrote 44 into rig.yaml while uvcvideo held the BRIO at 45."""
    for sharp, current in ((44, None), (44, 44), (63, 52)):
        cam = SteppedCamera(sharp=sharp, focus=60)
        uvc = {"power_line_frequency": 1, **({} if current is None else {"absolute_focus": current})}
        r = camera_tune.tune(cam, cam.grab, detector, uvc)
        assert all(v % 5 == 0 for k, v in cam.sets if k == "absolute_focus"), cam.sets
        assert r["absolute_focus"] % 5 == 0 and cam.lens == r["absolute_focus"]
        assert all(v % 5 == 0 for v in r["focus"]["scores"])
        assert r["was"]["absolute_focus"] == current, "what the config said, as it said it"
    assert r["absolute_focus"] in (60, 65), "a clearly sharper focus is still taken"


def test_the_current_focus_stays_unless_the_tuned_one_is_clearly_sharper(detector):
    """3 Dec: camera a went 56, 52, 48, 44, 48 over a few days of calibrations, each a new basis for
    the lens model; a focus one step from the sharpest is kept, a blurry one is replaced."""
    cam = Camera(sharp=43, focus=60)
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_focus": 40})
    assert r["absolute_focus"] == 40 and cam.lens == 40 and r["focus"]["ok"], r["focus"]
    scores = r["focus"]["scores"]
    assert max(scores, key=scores.get) == 45, "the sweep's best: looked at again and refused"
    c = r["focus"]["compared"]
    assert c["tuned"] - c["config"] < camera_tune.FOCUS_KEEP_MARGIN and "kept 40" in r["focus"]["kept"]
    cam = Camera(sharp=43, focus=60)
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_focus": 20})
    c = r["focus"]["compared"]
    assert r["absolute_focus"] in (40, 45) and r["focus"]["kept"] is None and cam.lens == r["absolute_focus"]
    assert c["tuned"] - c["config"] >= camera_tune.FOCUS_KEEP_MARGIN


def test_the_margin_is_what_decides(detector, monkeypatch):
    """No margin: the sweep's best is taken even one step from the current focus."""
    monkeypatch.setattr(camera_tune, "FOCUS_KEEP_MARGIN", -1.0)
    cam = Camera(sharp=44, focus=60)
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_focus": 40})
    assert r["absolute_focus"] == 45 and r["focus"]["kept"] is None


class FourStepCamera(Camera):
    """A camera whose driver keeps its focus on 4s: what it holds is what is tried and written."""

    def held(self, want):
        return {k: (4 * ((int(v) + 2) // 4) if k == "absolute_focus" else v) for k, v in want.items()}


def test_the_driver_s_own_step_decides_what_is_held(detector):
    cam = FourStepCamera(sharp=46, focus=60)
    r = camera_tune.tune(cam, cam.grab, detector, {"power_line_frequency": 1, "absolute_focus": 45})
    assert all(v % 4 == 0 for k, v in cam.sets if k == "absolute_focus"), cam.sets
    assert r["absolute_focus"] % 4 == 0 and cam.lens == r["absolute_focus"]
    assert set(r["focus"]["scores"]) <= {cam.held({"absolute_focus": v})["absolute_focus"] for v in range(0, 256)}
