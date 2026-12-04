"""The live preview on fake cameras: one encoding per camera frame for every viewer, at its rate,
idle without a viewer, slow while a run is busy, never encoding under the capture lock, and the
stills as full-resolution as before."""
import threading
import time

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from visual_calibration import capture, preview
from visual_calibration.preview import PreviewStream
from visual_calibration.rig_cameras import RigCameras
from visual_calibration.rig_config import RigConfig


pytestmark = pytest.mark.usefixtures("macos")          # these fakes model the Mac: AVFoundation indices


class Frames:
    """A camera at `fps`: frame n from n/fps seconds on; source() as RigCameras.frame gives it."""

    def __init__(self, fps=1000.0, size=(320, 240)):
        self.fps, self.size, self.t0, self.calls = fps, size, time.monotonic(), 0

    def __call__(self, since):
        self.calls += 1
        n = int((time.monotonic() - self.t0) * self.fps) + 1
        if since is not None and n <= since:
            return None
        return n, np.full((self.size[1], self.size[0], 3), n % 256, np.uint8)


def watch(stream, seconds):
    """Subscribe for `seconds`: the frame numbers notified, the bytes seen."""
    seen = []
    v = stream.subscribe(lambda: seen.append(stream.frame()))
    time.sleep(seconds)
    stream.unsubscribe(v)
    return seen


def test_one_encoding_per_frame_shared_by_every_viewer_at_its_rate():
    src = Frames(fps=1000.0)
    s = PreviewStream(src, fps=20.0, max_side=160)
    got = {}
    threads = [threading.Thread(target=lambda k=k: got.__setitem__(k, watch(s, 1.0))) for k in "xy"]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    s.close()
    x, y = got["x"], got["y"]
    assert 8 <= s.encoded <= 24                                          # 20 fps for 1 s, not the camera's 1000
    common = {n for n, _ in x} & {n for n, _ in y}
    assert len(common) >= len(x) - 2 and len(set(n for n, _ in x)) == len(x)
    bx, by = dict(x), dict(y)
    assert all(bx[n] is by[n] for n in common)                           # the same bytes, encoded once
    img = cv2.imdecode(np.frombuffer(x[-1][1], np.uint8), cv2.IMREAD_COLOR)
    assert img.shape == (120, 160, 3)                                    # 320 x 240 scaled to 160 on its long side


def test_a_frame_is_encoded_once_however_often_it_is_asked():
    src = Frames(fps=5.0)                                                # a slow camera, a fast preview
    s = PreviewStream(src, fps=50.0, max_side=64)
    seen = watch(s, 1.0)
    s.close()
    assert s.encoded <= 7 and s.repeats > 20 and len(seen) == s.encoded


def test_idle_without_a_viewer_and_only_the_tiles_while_asked(monkeypatch):
    monkeypatch.setattr(preview, "WANTED_S", 0.4)
    src = Frames()
    found = []
    s = PreviewStream(src, fps=50.0, max_side=64, detect=lambda img: found.append(img.shape) or {"n": len(found)})
    time.sleep(0.2)
    assert src.calls == 0 and s.encoded == 0                             # nobody: nothing taken, nothing made
    watch(s, 0.3)
    time.sleep(0.1)
    calls = src.calls
    time.sleep(0.3)
    assert src.calls == calls and not found                              # the last viewer gone: idle again
    assert s.tiles() is None                                             # asked: the detection starts
    time.sleep(0.3)
    t = s.tiles()
    encoded = s.encoded
    assert t["n"] >= 1 and t["size"] == [64, 48] and found[0] == (48, 64, 3) and len(found) <= 2   # ~2/s
    assert src.calls - calls <= 4                                        # no more frames taken than that
    time.sleep(0.8)                                                      # WANTED_S after the last ask: off
    n, calls = len(found), src.calls
    time.sleep(0.4)
    s.close()
    assert len(found) == n and src.calls == calls and s.encoded == encoded   # tiles alone encode nothing


def test_a_busy_run_drops_the_rate():
    busy = {"on": True}
    s = PreviewStream(Frames(), busy=lambda: busy["on"], fps=30.0, busy_fps=4.0, max_side=64)
    slow = len(watch(s, 1.0))
    busy["on"] = False
    fast = len(watch(s, 1.0))
    s.close()
    assert 2 <= slow <= 6 and fast >= 12


def test_a_failing_camera_is_said_and_asked_again(monkeypatch):
    monkeypatch.setattr(preview, "RETRY_S", 0.1)
    calls = []

    def source(since):
        calls.append(1)
        if len(calls) < 3:
            raise RuntimeError("camera b is not plugged in")
        return None if since else (1, np.zeros((10, 10, 3), np.uint8))
    s = PreviewStream(source, fps=50.0)
    v = s.subscribe()
    time.sleep(0.05)
    assert s.stats()["error"] == "camera b is not plugged in" and s.frame() is None
    time.sleep(0.4)
    assert s.stats()["error"] is None and s.frame()[0] == 1 and s.encoded == 1
    s.unsubscribe(v)
    s.close()


def test_a_frozen_camera_is_said_and_a_new_frame_clears_it(monkeypatch):
    monkeypatch.setattr(preview, "STALL_S", 0.2)
    live = {"on": True}
    src = Frames(fps=200.0)
    s = PreviewStream(lambda since: src(since) if live["on"] else None, fps=50.0, max_side=64, label="camera b")
    v = s.subscribe()
    time.sleep(0.15)
    assert s.error is None and s.frame() is not None
    live["on"] = False                                                   # frozen: no new frame comes
    time.sleep(0.4)
    assert s.error.startswith("camera b: no new frame for") and "frozen" in s.error
    live["on"] = True
    time.sleep(0.15)
    s.unsubscribe(v)
    s.close()
    assert s.error is None


def test_going_idle_forgets_the_last_frame_and_tiles():
    s = PreviewStream(Frames(fps=200.0), fps=50.0, max_side=64, detect=lambda img: {"n": 1})
    s.tiles()
    seen = watch(s, 0.3)
    assert seen and s.tiles() is not None
    old = s.frame()[0]
    time.sleep(preview.WANTED_S + 0.3)                                   # nobody watches or asks any more
    assert s.frame() is None
    got = []
    v = s.subscribe(lambda: got.append(s.frame()))
    assert s.frame() is None and s.tiles() is None                       # nothing stale for the newcomer
    time.sleep(0.2)
    s.unsubscribe(v)
    s.close()
    assert got and got[0][0] > old


@pytest.mark.filterwarnings("ignore::pytest.PytestUnhandledThreadExceptionWarning")
def test_a_failing_busy_slows_the_stream_and_a_dead_thread_restarts():
    s = PreviewStream(Frames(), busy=lambda: 1 / 0, fps=40.0, busy_fps=4.0, max_side=64)
    slow = len(watch(s, 1.0))
    assert 2 <= slow <= 6                                                # the rate is taken as busy
    s.close()
    calls = []

    def source(since):
        calls.append(1)
        if len(calls) == 1:
            raise SystemExit                                             # kills the thread
        return Frames()(since)
    s = PreviewStream(source, fps=50.0, max_side=64)
    s.subscribe()
    time.sleep(0.1)
    assert not s._threads["encode"].is_alive() and s.frame() is None
    seen = watch(s, 0.3)                                                 # a new viewer starts it again
    s.close()
    assert seen and s._threads["encode"].is_alive() is False


class OwnedLock:
    """A Lock that knows which thread holds it, and for how long it was held outside the grab thread."""

    def __init__(self):
        self.lock, self.owner, self.held = threading.Lock(), None, []

    def __enter__(self):
        self.lock.acquire()
        self.owner, self.since = threading.get_ident(), time.perf_counter()
        return self

    def __exit__(self, *exc):
        if not threading.current_thread().name.startswith("camera-"):
            self.held.append(time.perf_counter() - self.since)
        self.owner = None
        self.lock.release()


class FakeCap:
    def __init__(self, index, backend=None):
        self.size, self.n = [640, 480], 0

    def set(self, prop, value):
        if prop == cv2.CAP_PROP_FRAME_WIDTH:
            self.size[0] = int(value)
        elif prop == cv2.CAP_PROP_FRAME_HEIGHT:
            self.size[1] = int(value)
        return True

    def grab(self):
        time.sleep(0.004)                                               # a 250 fps camera
        self.n += 1
        return True

    def retrieve(self):
        return True, np.full((self.size[1], self.size[0], 3), self.n % 256, np.uint8)

    def release(self):
        pass


def test_never_encodes_under_the_capture_lock_and_the_stills_stay_full_size(monkeypatch):
    monkeypatch.setattr(cv2, "VideoCapture", FakeCap)
    cam = capture.SharedCamera.get(7, (1920, 1080))
    cam._io = owned = OwnedLock()
    try:
        cam.still()
        mine = []
        real_scaled, real_jpeg = preview.scaled, preview.jpeg

        def checked(f):
            def run(*a, **k):
                mine.append(owned.owner != threading.get_ident())       # never this thread's lock
                return f(*a, **k)
            return run
        monkeypatch.setattr(preview, "scaled", checked(real_scaled))
        monkeypatch.setattr(preview, "jpeg", checked(real_jpeg))
        s = PreviewStream(lambda since: cam.latest(since or 0), fps=50.0, max_side=480)
        v = s.subscribe()
        stills = []
        for _ in range(10):
            t = time.monotonic()
            img = cam.still(after=t)
            stills.append(img.shape)
            assert cam._t > t
            time.sleep(0.02)
        n, small = s.frame()
        s.unsubscribe(v)
        s.close()
        assert s.encoded >= 5 and mine and all(mine)
        assert set(stills) == {(1080, 1920, 3)}                         # the stills as before: full size
        assert cv2.imdecode(np.frombuffer(small, np.uint8), cv2.IMREAD_COLOR).shape == (270, 480, 3)
        assert max(owned.held) < 0.05                                   # the lock for a frame copy only
    finally:
        cam.close()


def test_the_mock_rig_streams_its_cameras():
    cams = RigCameras(RigConfig.load(), mock=True)
    try:
        s = cams.stream("a")
        assert cams.stream("a") is s and cams.stream("b") is not s
        seen = watch(s, 0.4)
        assert seen and seen[-1][1][:2] == b"\xff\xd8"
        assert cams.status()["cameras"][0]["preview"]["size"] == [preview.MAX_SIDE, preview.MAX_SIDE * 9 // 16]
    finally:
        cams.close()
    assert not cams.streams
