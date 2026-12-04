"""A camera's live preview for the page, made on the backend that owns the camera: the newest frame
scaled down and JPEG-encoded once per camera frame in a thread of its own, the same bytes for every
viewer (the console's MJPEG stream), and the tiles found in it a few times a second for the overlay.

It never gets in the way of the real work:
- a frame is taken with `source(since)`, the newest frame without waiting for another
  (capture.SharedCamera.latest: the capture lock held for the copy only); the stills of a sweep and
  of a hand run are their own, at full resolution, untouched;
- the scaling, the encoding and the tile detection run in this module's threads, outside any
  camera lock, on the scaled-down frame;
- nothing is encoded without a viewer, nothing detected unless the tiles were asked for lately,
  and while `busy()` (a hand run, the one button, a sweep, a solve) both drop to a low rate so the
  segmentation and the solves keep the CPU.

`source(since)` -> (token, frame) | None: a frame newer than the token given back (None at first);
`detect(small frame)` -> a JSON-ready dict, e.g. the tiles in it.
"""
from __future__ import annotations

import threading
import time
from collections.abc import Callable

import numpy as np

FPS = 12.0                 # frames encoded a second while someone watches ...
BUSY_FPS = 2.0             # ... and while a hand run, the one button, a sweep or a solve runs
MAX_SIDE = 1280            # px, the scaled frame's long side (both views side by side on the page)
QUALITY = 70               # JPEG
DETECT_S = 0.5             # the tiles twice a second ...
BUSY_DETECT_S = 2.0        # ... every 2 s while busy
WANTED_S = 3.0             # a request for the tiles keeps their detection on this long
RETRY_S = 1.5              # a camera that failed (unplugged, not identified) is asked again after this
STALL_S = 3.0              # no new camera frame this long while someone watches: said (frozen, unplugged?)


def scaled(img: np.ndarray, max_side: int) -> np.ndarray:
    """`img` with its long side at most `max_side` (INTER_AREA)."""
    s = max_side / max(img.shape[:2])
    if s >= 1:
        return img
    import cv2
    return cv2.resize(img, (round(img.shape[1] * s), round(img.shape[0] * s)), interpolation=cv2.INTER_AREA)


def jpeg(img: np.ndarray, quality: int) -> bytes:
    import cv2
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError("could not encode a JPEG")
    return buf.tobytes()


class PreviewStream:
    """One camera's preview: its newest frame scaled to `max_side`, encoded once per camera frame at
    most `fps` times a second while someone watches, its tiles (`detect`) while someone asks."""

    def __init__(self, source: Callable, busy: Callable[[], bool] | None = None, detect: Callable | None = None,
                 fps: float = FPS, busy_fps: float = BUSY_FPS, max_side: int = MAX_SIDE, quality: int = QUALITY,
                 name: str = "preview", label: str = "the camera"):
        self.source, self.busy, self.detect = source, busy or (lambda: False), detect
        self.fps, self.busy_fps, self.max_side, self.quality, self.name = fps, busy_fps, max_side, quality, name
        self.label = label                     # in what is said: "camera a"
        self._cond = threading.Condition()
        self._viewers: dict[int, Callable | None] = {}
        self._ids = 0
        self._token = None                     # the source's token of the newest frame taken
        self._seq = 0                          # frames scaled so far: the number of the newest
        self._small: np.ndarray | None = None  # the newest frame, scaled
        self._jpeg: tuple[int, bytes] | None = None
        self._tiles: dict | None = None
        self._wanted_until = 0.0
        self._detected = 0                     # the frame number the tiles are of
        self._stopped = False
        self._threads: dict[str, threading.Thread] = {}
        self._last_new: float | None = None    # when the source last gave a new frame, while active
        self.error: str | None = None          # why there is no frame: the source's error, or a stall
        self.encoded = self.detections = self.repeats = 0   # stats (repeats: a tick without a new camera frame)
        self._rate: list[float] = []           # when the last few frames were encoded

    # ---- viewers
    def subscribe(self, notify: Callable[[], None] | None = None) -> int:
        """A viewer of the JPEG frames from now on; `notify()` is called (from this module's thread) on
        each new one. Returns the viewer's id for unsubscribe()."""
        with self._cond:
            self._ids += 1
            self._viewers[self._ids] = notify
            self._start()
            self._cond.notify_all()
            return self._ids

    def unsubscribe(self, viewer: int) -> None:
        with self._cond:
            self._viewers.pop(viewer, None)

    @property
    def viewers(self) -> int:
        return len(self._viewers)

    def frame(self) -> tuple[int, bytes] | None:
        """The newest JPEG: (its frame number, the bytes), None before the first."""
        return self._jpeg

    def tiles(self) -> dict | None:
        """The newest detection {frame, size, ...detect's}, None before the first; asking keeps the
        detection on for WANTED_S."""
        with self._cond:
            self._wanted_until = time.monotonic() + WANTED_S
            self._start()
            self._cond.notify_all()
            return self._tiles

    def stats(self) -> dict:
        r = self._rate
        fps = (len(r) - 1) / (r[-1] - r[0]) if len(r) > 1 and r[-1] > r[0] else 0.0
        return {"viewers": self.viewers, "frame": self._seq, "encoded": self.encoded, "detections": self.detections,
                "repeats": self.repeats, "fps": round(fps, 1), "busy": self._busy(),
                "size": None if self._small is None else list(self._small.shape[1::-1]), "error": self.error}

    def close(self) -> None:
        with self._cond:
            self._stopped = True
            self._cond.notify_all()
        for t in self._threads.values():
            if t is not threading.current_thread():
                t.join(timeout=5.0)

    # ---- threads
    def _start(self) -> None:
        """The threads running: started on first use, and again if one died."""
        if self._stopped:
            return
        loops = {"encode": self._encode_loop, **({"tiles": self._detect_loop} if self.detect is not None else {})}
        for k, loop in loops.items():
            t = self._threads.get(k)
            if t is None or not t.is_alive():
                t = self._threads[k] = threading.Thread(target=loop, daemon=True, name=f"{self.name}-{k}")
                t.start()

    def _busy(self) -> bool:
        try:
            return bool(self.busy())
        except Exception:                      # never the preview's end: slow, to be safe
            return True

    def _wanted(self) -> bool:
        return self.detect is not None and time.monotonic() < self._wanted_until

    def _active(self) -> bool:
        return bool(self._viewers) or self._wanted()

    def _sleep(self, seconds: float) -> None:
        """Sleep this long, or until close() (a viewer arriving does not shorten it: the rate holds)."""
        end = time.monotonic() + seconds
        with self._cond:
            while not self._stopped and (left := end - time.monotonic()) > 0:
                self._cond.wait(left)

    def _encode_loop(self) -> None:
        while True:
            with self._cond:
                if not self._active():         # idle: a viewer coming later gets nothing from before
                    self._jpeg = self._tiles = self._small = self.error = self._last_new = None
                while not self._stopped and not self._active():
                    self._cond.wait()          # nobody watches, nobody asks for the tiles
                if self._stopped:
                    return
                if self._last_new is None:
                    self._last_new = time.monotonic()
            t0 = time.monotonic()
            try:
                got = self.source(self._token)
                if got is not None:
                    self._publish(*got)
                else:
                    self.repeats += 1          # no new camera frame since the last: nothing to encode
                    quiet = t0 - (self._last_new or t0)
                    if self._viewers and quiet >= STALL_S:
                        self.error = f"{self.label}: no new frame for {quiet:.0f} s (frozen, or unplugged?)"
                rate = self.busy_fps if self._busy() else self.fps
                if not self._viewers:          # only the tiles asked for: a frame as often as they are found
                    rate = min(rate, 1.0 / DETECT_S)
                pause = 1.0 / rate - (time.monotonic() - t0)
            except Exception as e:             # unplugged, not identified, closed: said, asked again later
                self.error = str(e) or type(e).__name__
                pause = RETRY_S
            self._sleep(pause)

    def _publish(self, token, img: np.ndarray) -> None:
        small = scaled(img, self.max_side)
        del img                                # the full frame is not kept
        data = jpeg(small, self.quality) if self._viewers else None
        with self._cond:
            self._token, self._seq, self._small = token, self._seq + 1, small
            self._last_new, self.error = time.monotonic(), None
            if data is not None:
                self._jpeg = (self._seq, data)
                self.encoded += 1
                self._rate = [*self._rate[-9:], time.monotonic()]
            notify = [n for n in self._viewers.values() if n is not None] if data is not None else []
            self._cond.notify_all()
        for n in notify:
            try:
                n()
            except Exception:                  # a viewer gone (its loop closed): its own unsubscribe follows
                pass

    def _detect_loop(self) -> None:
        while True:
            with self._cond:
                while not self._stopped and not (self._wanted() and self._small is not None
                                                 and self._seq > self._detected):
                    if not self._wanted():
                        self._tiles = None     # nobody asks: the next one to ask gets fresh tiles only
                    self._cond.wait(max(0.05, self._wanted_until - time.monotonic()) if self._wanted() else None)
                if self._stopped:
                    return
                seq, small = self._seq, self._small
            t0 = time.monotonic()
            try:
                found = self.detect(small)
            except Exception as e:
                found = {"error": str(e) or type(e).__name__}
            with self._cond:
                self._detected = seq
                self._tiles = {**(found or {}), "frame": seq, "size": [int(small.shape[1]), int(small.shape[0])]}
                self.detections += 1
            self._sleep((BUSY_DETECT_S if self._busy() else DETECT_S) - (time.monotonic() - t0))
