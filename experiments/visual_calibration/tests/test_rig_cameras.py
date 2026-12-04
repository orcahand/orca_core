"""The rig's camera service on fakes: two BRIOs told apart by serial (uvcc) while OpenCV numbers
the streams by AVFoundation unique id; the blink proves which stream is which; the tile check
catches a camera on the other mount; every preflight starts from config.yaml and the USB bus as
they are now; nothing is captured before a passing preflight."""
import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

pytest.importorskip("cv2")

from visual_calibration import rig_cameras as rc
from visual_calibration.rig_cameras import CameraIdentityError, RigCameras, UnknownCamera, avfoundation_index
from visual_calibration.rig_config import RigConfig, get_rig_path
from visual_calibration.uvc import wanted


pytestmark = pytest.mark.usefixtures("macos")          # these fakes model the Mac: ioreg, system_profiler, uvcc

VENDOR, PRODUCT = 1133, 2142
FACETIME = "FACE0000000000000000000000000001"          # the built-in camera: listed first, sorted last


class World:
    """USB (serial -> location, controls) and AVFoundation (system_profiler's list; OpenCV's streams by index)."""

    def __init__(self, rig, streams=("SA", "SB", "FACETIME"), plugged=("SA", "SB")):
        self.streams, self.plugged = list(streams), set(plugged)
        self.location = {"SA": 0x14100000, "SB": 0x14200000}
        self.extra: list[str] = []                     # other video devices' unique ids
        self.controls = {s: wanted(rig.cameras[c]["uvc"]) for c, s in (("a", "SA"), ("b", "SB"))}
        self.listings = 0

    def uid(self, serial):
        return f"0x{self.location[serial]:x}{VENDOR:04x}{PRODUCT:04x}"

    def devices(self):
        self.listings += 1
        return [{"name": "BRIO", "vendor": VENDOR, "product": PRODUCT, "serial": s, "location": self.location[s],
                 "address": i} for i, s in enumerate(sorted(self.plugged))]

    def av(self):
        return [{"name": "FaceTime HD Camera", "unique_id": FACETIME}, *({"unique_id": u} for u in self.extra),
                *({"name": "BRIO", "unique_id": self.uid(s)} for s in sorted(self.plugged, reverse=True))]

    def open(self, index, size):
        return FakeStream(self, index)

    def uvcc(self, uvc):
        return FakeUvcc(self, uvc["device"]["serial"])


class FakeStream:
    def __init__(self, world, index):
        self.world, self.index, self.opens, self._stopped = world, index, 1, False
        self.on_still = None

    def still(self, after=None, timeout=10.0):
        if self._stopped:
            raise RuntimeError("closed")
        if self.on_still:
            self.on_still()
        serial = self.world.streams[self.index]
        exposure = self.world.controls.get(serial, {}).get("absolute_exposure_time", 300)
        return np.full((24, 32, 3), min(240, 0.4 * exposure) + 10 * self.index, np.uint8)

    def close(self):
        self._stopped = True


class FakeUvcc:
    def __init__(self, world, serial):
        self.world, self.serial = world, serial

    def export(self):
        return dict(self.world.controls[self.serial])

    def set(self, control, value):
        self.world.controls[self.serial][control] = value


def edit_config(rig, edit):
    path = Path(rig.path) / "config.yaml"
    cfg = yaml.safe_load(path.read_text())
    edit(cfg)
    path.write_text(yaml.safe_dump(cfg, sort_keys=False))


@pytest.fixture
def rig(tmp_path):
    """The rig with both cameras enabled and their serials set, nothing calibrated."""
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference*.yaml"))
    (path / "calibration.yaml").write_text("calibrated_at: null\nhistory: []\n")
    rig = RigConfig.load(path=str(path))

    def edit(cfg):
        cfg["cameras"]["b"]["enabled"] = True
        for c, s in (("a", "SA"), ("b", "SB")):
            cfg["cameras"][c]["uvc"]["device"]["serial"] = s
    edit_config(rig, edit)
    return RigConfig.load(path=str(path))


def service(rig, world):
    return RigCameras(rig, open_camera=world.open, uvcc=world.uvcc, devices=world.devices, av_devices=world.av)


def test_serial_picks_the_index_and_the_blink_proves_it(rig):
    world = World(rig)                       # system_profiler lists FaceTime, B, A; OpenCV sorts by unique id
    cams = service(rig, world)
    with pytest.raises(CameraIdentityError, match="preflight"):
        cams.stills()                                                    # nothing before the check
    r = cams.preflight()
    assert cams.indices == {"a": 0, "b": 1} and r["identified_by"] == "serial" and "reordered" not in r
    assert r["blink"]["a"]["a"] > 0.8 and r["blink"]["a"]["b"] == 0.0
    assert world.controls["SA"]["absolute_exposure_time"] == 300         # the blink put it back
    frames = cams.stills()
    assert set(frames) == {"a", "b"} and frames["a"][0, 0, 0] == 120 and frames["b"][0, 0, 0] == 130
    with pytest.raises(UnknownCamera):
        cams.still("c")


def test_a_stream_order_unlike_the_unique_ids_is_found_by_the_blink(rig):
    world = World(rig, streams=("SB", "SA", "FACETIME"))
    cams = service(rig, world)
    r = cams.preflight()
    assert r["reordered"] == {"a": "b", "b": "a"} and cams.indices == {"a": 1, "b": 0}
    assert cams.stills()["a"][0, 0, 0] == 130                            # index 1: cam A's frames


def test_refuses_a_missing_or_silent_camera(rig):
    with pytest.raises(CameraIdentityError, match="camera b .*not plugged in"):
        service(rig, World(rig, plugged=("SA",))).preflight()
    cams = service(rig, World(rig, streams=("SA", "FACETIME", "SB")))   # index 1 is another camera
    with pytest.raises(CameraIdentityError, match="camera b: dimming it .*no stream"):
        cams.preflight()
    with pytest.raises(CameraIdentityError):
        cams.stills()


def test_both_cameras_with_serials_are_required(rig):
    edit_config(rig, lambda cfg: cfg["cameras"]["b"]["uvc"]["device"].update(serial=None))
    cams = service(rig, World(rig))
    with pytest.raises(CameraIdentityError, match="camera b: no serial"):
        cams.preflight()
    with pytest.raises(CameraIdentityError, match="no serial"):
        cams.lock_controls()                                             # the controls too: by serial only
    edit_config(rig, lambda cfg: cfg["cameras"]["b"]["uvc"]["device"].update(serial="SB"))
    assert cams.preflight()["indices"] == {"a": 0, "b": 1}              # set after startup: picked up
    edit_config(rig, lambda cfg: cfg["cameras"]["b"].update(enabled=False))
    with pytest.raises(CameraIdentityError, match="need 2"):
        cams.preflight()


def test_a_replug_renumbers_and_the_next_preflight_follows(rig):
    world = World(rig)
    cams = service(rig, world)
    cams.preflight()
    a, b = cams.cams["a"], cams.cams["b"]
    world.location["SB"] = 0x14300000                                    # B on another port: a new unique id,
    world.extra = ["0x1420ffff0000aaaa"]                                 # sorted after another device's
    world.streams = ["SA", "X", "SB", "FACETIME"]
    b.opens += 1                                                         # the old capture noticed the unplug
    with pytest.raises(CameraIdentityError):
        cams.stills()
    r = cams.preflight()
    assert r["indices"] == {"a": 0, "b": 2} and cams.cams["a"] is a and cams.cams["b"] is not b and b._stopped
    assert set(cams.stills()) == {"a", "b"}


def test_twin_cameras_at_one_usb_address_are_named_as_the_likely_cause(rig):
    """Two BRIOs on ports of different USB controllers both get address 1: uvcc, selecting by vendor,
    product and address, dims camera A for B too, and the preflight says why."""
    class TwinAddresses(World):
        def devices(self):
            return [{**d, "address": 1} for d in super().devices()]

        def uvcc(self, uvc):
            return FakeUvcc(self, "SA")                                  # both reach the first one found

    with pytest.raises(CameraIdentityError, match=r"darkened the same stream: \{'a': 'a', 'b': 'a'\}; cameras a and b "
                       r"share USB address 1.*one USB 3 hub, so they get different addresses"):
        service(rig, TwinAddresses(rig)).preflight()
    class OtherCause(TwinAddresses):
        def devices(self):
            return World.devices(self)                                   # addresses 0 and 1: not this
    with pytest.raises(CameraIdentityError, match=r"darkened the same stream: \{'a': 'a', 'b': 'a'\}$"):
        service(rig, OtherCause(rig)).preflight()


def test_a_capture_reopened_during_the_stills_is_refused(rig):
    cams = service(rig, World(rig))
    cams.preflight()
    cams.stills()

    def reopen():
        cams.cams["a"].opens += 1
    cams.cams["b"].on_still = reopen
    with pytest.raises(CameraIdentityError, match="reopened while"):
        cams.stills()
    cams.cams["b"].on_still = None
    with pytest.raises(CameraIdentityError):
        cams.still("a")
    cams.preflight()
    assert set(cams.stills()) == {"a", "b"}


def test_previews_reuse_the_device_listing_while_a_camera_is_missing(rig):
    world = World(rig, plugged=("SA",))
    cams = service(rig, world)
    for _ in range(3):
        with pytest.raises(CameraIdentityError, match="not plugged in"):
            cams.frame("a")
    assert world.listings == 1
    with pytest.raises(CameraIdentityError):
        cams.preflight()                                                 # a preflight always lists afresh
    assert world.listings == 2


def test_tile_check_catches_cameras_on_each_others_mounts(rig):
    from test_two_cameras import synthetic
    _, photos, *_ = synthetic(np.random.default_rng(3), stops=(90.0,))
    dets = {p.camera: p.detections for p in photos}

    class Detector:
        obj = rig_obj(rig)

        def detect(self, img):
            return dets["ab"[int(img[0, 0, 0])]]

    cams = service(rig, World(rig))
    frames = {"a": np.zeros((2, 2, 3), np.uint8), "b": np.ones((2, 2, 3), np.uint8)}
    r = cams.tile_check(Detector(), frames)
    assert abs(r["a"]["height_mm"] - 249) < 30 and abs(r["b"]["height_mm"] - 470) < 30
    with pytest.raises(CameraIdentityError, match="camera a is .*camera b's height"):
        cams.tile_check(Detector(), {"a": frames["b"], "b": frames["a"]})


def rig_obj(rig):
    from visual_calibration.calibration_object import CalibrationObject
    return CalibrationObject.from_config(rig.raw["calibration_object"])


def test_mock_and_its_frames():
    rig = RigConfig.load()
    cams = RigCameras(rig, mock=True)
    assert cams.preflight()["identified_by"] == "mock"
    token, img = cams.frame("a")
    assert img.shape == (2160, 3840, 3) and cams.frame("a", token) is None and set(cams.stills()) == set(rig.active_cameras)
    assert rc.encode(img, "jpg")[:2] == b"\xff\xd8" and rc.encode(img)[:4] == b"\x89PNG"


def test_a_stream_is_made_once_slows_for_a_preflight_and_nothing_opens_after_close(rig):
    """The first stream() opens the cameras; asking again neither opens nor waits for the lock (a
    preflight holding it for seconds); the preview counts as busy while a preflight runs; after
    close() nothing opens a camera again, a stream asking for a frame included."""
    import threading
    world = World(rig)
    cams = service(rig, world)
    s = cams.stream("a")
    listings = world.listings
    held, release = threading.Event(), threading.Event()

    def preflight_like():
        with cams.lock:
            held.set()
            release.wait(5)
    t = threading.Thread(target=preflight_like)
    t.start()
    held.wait(5)
    assert cams.stream("a") is s and world.listings == listings          # neither opened nor locked
    release.set()
    t.join()
    seen = {}
    world_still = FakeStream.still

    def still(self, after=None, timeout=10.0):
        seen["busy"] = s.busy()
        return world_still(self, after, timeout)
    FakeStream.still = still
    try:
        cams.preflight()
    finally:
        FakeStream.still = world_still
    assert seen["busy"] is True and s.busy() is False and cams.status()["checking"] is False
    opened = list(cams.cams.values())
    cams.close()
    for ask in (lambda: cams.frame("a"), cams.open, lambda: cams.stream("b")):
        with pytest.raises(CameraIdentityError, match="closed"):
            ask()
    assert opened and all(x._stopped for x in opened) and not cams.streams and s._stopped


def test_avfoundation_index_sorts_by_unique_id():
    w = World.__new__(World)
    w.location = {"SA": 0x14100000, "SB": 0x14200000}
    dev = {"vendor": VENDOR, "product": PRODUCT, "location": w.location["SB"]}
    av = [{"unique_id": FACETIME}, {"unique_id": w.uid("SB")}, {"unique_id": w.uid("SA")}]
    assert avfoundation_index(dev, av) == 1 and avfoundation_index({**dev, "location": w.location["SA"]}, av) == 0
    assert avfoundation_index({**dev, "location": 1}, av) is None


class LiveStream(FakeStream):
    """A capture whose frames can stop (unplugged: the old capture idles on its dead device)."""
    idle = 0.0

    def idle_s(self):
        return self.idle

    def latest(self, since=0):
        return None if self._stopped or self.idle else (since + 1, self.still())


def test_a_camera_re_plugged_elsewhere_is_found_again_without_a_restart(rig, monkeypatch):
    """26 Nov: camera A was replugged; its capture stayed "open" on frames 538 s old until a restart.
    A capture with no frame for STALE_S has the cameras resolved again by serial: while the camera
    is off USB its capture is closed (its old index may be the other camera's now) and it is lost;
    back on another port, it is opened at its new index. The preflight is needed again, and says so."""
    monkeypatch.setattr(rc, "HEAL_S", 0.0)
    world = World(rig)
    world.open = lambda index, size: LiveStream(world, index)
    cams = service(rig, world)
    cams.preflight()
    a, b = cams.cams["a"], cams.cams["b"]
    assert cams.frame("a") is not None and cams.status()["cameras"][0]["stale"] is None

    world.plugged.discard("SA")                                       # unplugged: A's frames stop
    world.streams = ["SB", "FACETIME"]
    a.idle = rc.STALE_S + 1
    assert cams.status()["cameras"][0]["stale"] == f"no frame for {rc.STALE_S + 1:.0f} s"    # said, nothing opened
    with pytest.raises(CameraIdentityError, match="camera a .*not plugged in"):
        cams.frame("a")                                               # the preview says why
    st = {c["name"]: c for c in cams.status()["cameras"]}
    assert a._stopped and "a" not in cams.cams and st["a"]["lost"]["why"].startswith("camera a (serial SA")
    assert cams.cams["b"] is b and not b._stopped and cams.frame("b") is not None     # B goes on
    with pytest.raises(CameraIdentityError, match="run the camera preflight.*camera a: lost at"):
        cams.stills()

    world.plugged.add("SA")                                           # back, on another port: a new index
    world.location["SA"] = 0x14300000
    world.streams = ["SB", "SA", "FACETIME"]
    assert cams.frame("a") is not None
    assert cams.indices == {"a": 1, "b": 0} and cams.cams["a"].index == 1 and b._stopped    # B's index moved too
    st = {c["name"]: c for c in cams.status()["cameras"]}
    assert st["a"]["lost"] is None and "found again at index 1" in st["a"]["note"] and not cams.status()["checked"]
    with pytest.raises(CameraIdentityError, match="preflight"):
        cams.stills()                                                 # the hand run takes a new preflight on this
    r = cams.preflight()
    assert r["indices"] == {"a": 1, "b": 0} and set(cams.stills()) == {"a", "b"}
    assert all(c["note"] is None for c in cams.status()["cameras"])


def test_a_capture_that_reopened_itself_at_a_taken_index_is_replaced(rig, monkeypatch):
    """A capture reopens its own index after failed reads; after a replug that index may be the other
    camera's. Resolved again by serial, each camera gets the index that is its own."""
    monkeypatch.setattr(rc, "HEAL_S", 0.0)
    world = World(rig)
    world.open = lambda index, size: LiveStream(world, index)
    cams = service(rig, world)
    cams.preflight()
    a, b = cams.cams["a"], cams.cams["b"]
    world.location["SA"] = 0x14300000                                 # A re-plugged: now sorted after B
    world.streams = ["SB", "SA", "FACETIME"]
    a.opens += 1                                                      # ... and its capture reopened index 0: B's
    assert cams.heal() == {"a": "its capture reopened itself"}
    assert cams.indices == {"a": 1, "b": 0} and a._stopped and b._stopped
    assert [cams.cams[c].index for c in "ab"] == [1, 0] and cams.verified is None
    assert cams.heal() == {}, "the new captures' reopen counts taken: not unwell again"


def test_the_mock_cameras_never_heal(tmp_path):
    cams = RigCameras(RigConfig.load(), mock=True)
    cams.open()
    assert cams.heal() == {} and cams.lost == {}


def test_a_capture_that_reopened_itself_is_never_trusted(rig, monkeypatch):
    """A (index 0) unplugged: B renumbers to 0 and A's capture, reopening its own index, reads B's
    camera, frames and all. It is closed and A lost (B, plugged in, is not); back on the same port,
    A gets a capture of its own, not that one."""
    monkeypatch.setattr(rc, "HEAL_S", 0.0)
    world = World(rig)
    world.open = lambda index, size: LiveStream(world, index)
    cams = service(rig, world)
    cams.preflight()
    a, b = cams.cams["a"], cams.cams["b"]
    world.plugged.discard("SA")
    world.streams = ["SB", "FACETIME"]
    a.opens += 1                                                      # now on index 0: B's camera
    b.idle = rc.STALE_S + 1                                           # and B's old capture went quiet
    assert cams.heal() == {"a": rc.REOPENED, "b": f"no frame for {rc.STALE_S + 1:.0f} s"}
    assert a._stopped and b._stopped and set(cams.lost) == {"a", "b"}
    assert cams.lost["a"]["why"].startswith("camera a (serial SA") and cams.lost["b"]["why"].startswith("on USB")
    world.plugged.add("SA")                                           # back on the same port
    world.streams = ["SA", "SB", "FACETIME"]
    cams.heal()
    assert cams.lost == {} and cams.cams["a"] is not a and cams.cams["a"].index == 0 and cams.cams["b"].index == 1
    assert cams.preflight()["indices"] == {"a": 0, "b": 1}


@pytest.mark.parametrize("ends", ["tuned", "refused", "stopped"])
def test_a_tune_leaves_the_cameras_unchecked_however_it_ends(rig, monkeypatch, ends):
    """Review 26 Nov: a tune that failed half way (or finished) left the cameras checked, so the
    stills went on at controls no preflight had locked."""
    from visual_calibration import camera_tune
    world = World(rig)
    cams = service(rig, world)
    cams.preflight()

    def tune(u, grab, detector, uvc, check=None):
        u.set("absolute_focus", 33)
        if ends == "refused":
            raise camera_tune.TuneError("sees 0 tile corners")
        if ends == "stopped":
            raise RuntimeError("stopped")
        return {"absolute_focus": 33, "absolute_exposure_time": 300}
    monkeypatch.setattr(camera_tune, "tune", tune)
    if ends == "tuned":
        assert set(cams.tune(detector=None)) == {"a", "b"}
    else:
        with pytest.raises((CameraIdentityError, RuntimeError)):
            cams.tune(detector=None)
    assert not cams.ok
    with pytest.raises(CameraIdentityError, match="preflight"):
        cams.stills()
    cams.preflight()
    assert world.controls["SA"]["absolute_focus"] == wanted(rig.cameras["a"]["uvc"])["absolute_focus"]
    assert set(cams.stills()) == {"a", "b"}


def test_a_lost_camera_then_disabled_is_not_looked_for_any_more(rig, monkeypatch):
    """Review 26 Nov: camera B unplugged (lost), then disabled in config.yaml: every heal still listed
    the USB bus for it, for good; and a passing preflight left a lost camera it did not use."""
    monkeypatch.setattr(rc, "HEAL_S", 0.0)
    world = World(rig)
    world.open = lambda index, size: LiveStream(world, index)
    cams = service(rig, world)
    cams.preflight()
    world.plugged.discard("SB")
    world.streams = ["SA", "FACETIME"]
    cams.cams["b"].idle = rc.STALE_S + 1
    cams.heal()
    assert set(cams.lost) == {"b"} and "b" in cams.notes
    edit_config(rig, lambda cfg: cfg["cameras"]["b"].update(enabled=False))
    with pytest.raises(CameraIdentityError, match="1 camera"):
        cams.preflight()                                              # config.yaml read again: B is gone
    assert cams.lost == {} and "b" not in cams.notes
    n = world.listings
    for _ in range(3):
        cams.heal()
    assert world.listings == n, "nothing to look for"
    edit_config(rig, lambda cfg: cfg["cameras"]["b"].update(enabled=True))
    world.plugged.add("SB")
    world.streams = ["SA", "SB", "FACETIME"]
    cams.preflight()
    cams.lost["c"], cams.notes["c"] = {"since": "00:00:00", "why": "unplugged"}, "lost"     # no such camera now
    cams.heal()
    assert cams.lost == {} and cams.notes == {}
    cams.lost["a"] = {"since": "00:00:00", "why": "stale"}
    cams.preflight()
    assert cams.lost == {}, "a passing preflight has every camera"
