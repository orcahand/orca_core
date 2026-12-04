"""SharedCamera: one capture per camera, newest frame only, stills without reopening, released on close;
the preview's newest frame without waiting."""
import sys
import threading
import time

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")

from visual_calibration import capture


class FakeCap:
    opened, released = [], []

    def __init__(self, index, backend=None, fail_after=None):
        self.index, self.n, self.fail_after = index, 0, fail_after
        self.size = [640, 480]
        self.lock = threading.Lock()
        FakeCap.opened.append(self)

    def set(self, prop, value):
        if prop == cv2.CAP_PROP_FRAME_WIDTH:
            self.size[0] = int(value)
        elif prop == cv2.CAP_PROP_FRAME_HEIGHT:
            self.size[1] = int(value)
        return True

    def grab(self):
        time.sleep(0.002)
        if self.fail_after is not None and self.n >= self.fail_after:
            return False
        with self.lock:
            self.n += 1
        return True

    def retrieve(self):
        with self.lock:
            return True, np.full((self.size[1], self.size[0], 3), self.n % 256, np.uint8)

    def release(self):
        FakeCap.released.append(self)


@pytest.fixture(autouse=True)
def fake(monkeypatch):
    FakeCap.opened, FakeCap.released = [], []
    monkeypatch.setattr(cv2, "VideoCapture", FakeCap)
    yield
    for cam in list(capture.SharedCamera._cams.values()):
        cam.close()


def test_one_capture_newest_frame_and_release():
    cam = capture.SharedCamera.get(0, (64, 48))
    assert capture.SharedCamera.get(0, (64, 48)) is cam              # shared, not reopened
    a = cam.still()
    t = time.monotonic()
    b = cam.still(after=t)
    assert a.shape == (48, 64, 3) and cam.frames > 1 and len(FakeCap.opened) == 1
    assert b[0, 0, 0] != a[0, 0, 0] or cam.frames > 255                # a newer frame than the request
    cam.close()
    assert FakeCap.released == FakeCap.opened and not cam._thread.is_alive()
    with pytest.raises(RuntimeError):
        cam.still(timeout=0.1)


def test_reopens_after_read_failures(monkeypatch):
    monkeypatch.setattr(capture, "REOPEN_BACKOFF_S", 0.01)
    monkeypatch.setattr(capture, "REOPEN_AFTER", 5)
    orig = FakeCap.__init__
    monkeypatch.setattr(FakeCap, "__init__", lambda self, i, b=None: orig(self, i, b, fail_after=3 if not FakeCap.opened else None))
    cam = capture.SharedCamera.get(1, (32, 24))
    time.sleep(0.1)                                                     # the first device has stopped delivering
    cam.still(after=time.monotonic(), timeout=2.0)
    assert cam.opens == 2 and FakeCap.released[0] is FakeCap.opened[0]


def test_memory_stays_bounded():
    """Thousands of frames through the reader: nothing accumulates (one frame in the driver, none held)."""
    import tracemalloc
    cam = capture.SharedCamera.get(2, (320, 240))
    cam.still()
    tracemalloc.start()
    base = tracemalloc.get_traced_memory()[0]
    for _ in range(200):
        cam.still()
    grown = tracemalloc.get_traced_memory()[0] - base
    tracemalloc.stop()
    assert cam.frames > 200 and grown < 2 * 320 * 240 * 3


def test_reopens_when_another_client_switches_the_mode(monkeypatch):
    """A browser asking for 1080p switches the shared device: wrong-sized frames for longer than
    WRONG_SIZE_S make the reader reopen at our size."""
    monkeypatch.setattr(capture, "REOPEN_BACKOFF_S", 0.01)
    monkeypatch.setattr(capture, "WRONG_SIZE_S", 0.1)
    cam = capture.SharedCamera.get(3, (64, 48))
    cam.still()
    FakeCap.opened[0].size[:] = [32, 24]                                # the mode switch
    img = cam.still(timeout=3.0)
    assert img.shape == (48, 64, 3) and cam.opens == 2 and cam.wrong > 0


def test_latest_is_the_newest_grab_without_waiting():
    """The preview's frame: the newest grab, never waiting for the next; nothing when none is newer."""
    cam = capture.SharedCamera.get(4, (64, 48))
    cam.still()
    seq, img = cam.latest()
    assert img.shape == (48, 64, 3) and seq >= 1
    t = time.monotonic()
    assert cam.latest(cam._seq + 1) is None and time.monotonic() - t < 0.01
    time.sleep(0.05)
    newer, _ = cam.latest(seq)
    assert newer > seq
    cam.close()
    assert cam.latest() is None


def test_only_a_frame_of_another_size_counts_as_a_mode_switch(monkeypatch):
    """A retrieve that yields no frame is not a mode switch: nothing counted, no reopen, the last
    shape kept; only frames of another size are, in still() and latest() alike."""
    monkeypatch.setattr(capture, "WRONG_SIZE_S", 0.05)
    monkeypatch.setattr(capture, "REOPEN_BACKOFF_S", 0.01)
    cam = capture.SharedCamera.get(5, (64, 48))
    cam.still()
    cap = FakeCap.opened[0]
    real = cap.retrieve
    cap.retrieve = lambda: (False, None)
    for _ in range(5):
        assert cam.latest() is None
        time.sleep(0.02)
    assert cam.wrong == 0 and not cam._reopen and cam.last_shape == (64, 48) and cam.opens == 1
    cap.retrieve = real
    cap.size[:] = [32, 24]                                              # now a mode switch
    assert cam.latest() is None and cam.wrong == 1 and cam.last_shape == (32, 24)
    assert cam.still(timeout=3.0).shape == (48, 64, 3) and cam.opens == 2   # reopened at ours
    cam.close()


def test_idle_counts_from_the_last_frame_not_from_its_own_reopens(monkeypatch):
    """A camera gone (unplugged) sends no frame; its capture reopening itself does not hide that."""
    monkeypatch.setattr(capture, "REOPEN_BACKOFF_S", 0.0)
    monkeypatch.setattr(capture, "REOPEN_AFTER", 2)
    monkeypatch.setattr(cv2, "VideoCapture", lambda i, b=None: FakeCap(i, b, fail_after=0 if FakeCap.opened else 3))
    cam = capture.SharedCamera.get(3, (64, 48))
    cam.still()
    time.sleep(0.3)
    assert cam.opens > 2 and cam.idle_s() >= 0.25                   # reopened again and again, still idle


def test_linux_opens_dev_video_n_through_v4l2_as_mjpg_before_its_size(monkeypatch):
    """A BRIO gives 4K only as MJPG: the format is asked for before the size, then a frame rate the
    Pi's CPU keeps up with (macOS: AVFoundation, at the camera's rate)."""
    calls = []

    class Cap(FakeCap):
        def __init__(self, index, backend=None):
            calls.append(("open", index, backend))
            super().__init__(index, backend)

        def set(self, prop, value):
            calls.append((prop, value))
            return super().set(prop, value)
    monkeypatch.setattr(cv2, "VideoCapture", Cap)
    monkeypatch.setattr(sys, "platform", "linux")
    cam = capture.SharedCamera.get(2, (64, 48))
    assert cam.still().shape == (48, 64, 3)
    assert calls[:6] == [("open", 2, cv2.CAP_V4L2), (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG")),
                         (cv2.CAP_PROP_FRAME_WIDTH, 64), (cv2.CAP_PROP_FRAME_HEIGHT, 48),
                         (cv2.CAP_PROP_FPS, capture.LINUX_FPS), (cv2.CAP_PROP_BUFFERSIZE, 1)]
    cam.close()
    calls.clear()
    capture.SharedCamera.get(2, (64, 48), fps=10).close()
    assert (cv2.CAP_PROP_FPS, 10) in calls
    monkeypatch.setattr(sys, "platform", "darwin")
    calls.clear()
    capture.SharedCamera.get(2, (64, 48), fps=10)
    assert calls[:2] == [("open", 2, cv2.CAP_AVFOUNDATION), (cv2.CAP_PROP_FRAME_WIDTH, 64)]
    assert not any(c[0] in (cv2.CAP_PROP_FPS, cv2.CAP_PROP_FOURCC) for c in calls)
