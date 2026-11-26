"""The rig's cameras, owned by one process on the rig Mac (the console's backend): every enabled
camera of config.yaml `cameras:` opened once (capture.SharedCamera), told apart, its UVC controls
locked, and a still from each on request. The rig calibration's sweeps and the hand run take
every photo through here; the page only shows a preview of it. Both cameras are required.

Which OpenCV index is which camera: AVFoundation may renumber its devices on a replug, and two
BRIOs look the same to OpenCV. So the index comes from the camera's USB serial (serial -> USB
location -> AVFoundation unique id -> its place among the devices sorted by unique id, the order
OpenCV's AVFoundation backend uses), and `preflight` proves it before a photo counts. Two cameras
that report the same serial are told apart by their USB location as well (`match_cameras`): they
must then stay on their ports. `python -m visual_calibration.sweep --assign-cameras` writes both.

- blink: each camera's exposure is cut through uvcc, which selects the camera by its serial (and
  location); the one stream that darkens is that camera (a clean swap of the opened streams is
  taken as found);
- tiles (the tower on the plate, rig calibration only): each camera's height above the plate,
  from PnP on the tiles it sees, must match its mount (cam A ~250 mm, cam B ~470 mm). A camera
  on the other mount, or serials swapped in config.yaml, fails here.

Every preflight starts from scratch: config.yaml read again, the serials resolved again, a camera
whose index changed (a replug) reopened. A camera missing, a stream that does not answer the
blink, or a camera at the other's height: CameraIdentityError, and no still is handed out until a
preflight passes. A capture reopened since (a replug) needs a new preflight, also when it
happens while the stills are taken.

The page's live view is each camera's `stream` (visual_calibration.preview): the newest frame
scaled down and encoded once in a thread of its own, the stills untouched. It needs no preflight
(the operator aims by it) and opens the cameras when none is open; it slows down while a preflight
runs (`checking`).
"""
from __future__ import annotations

import json
import subprocess
import threading
import time
from collections.abc import Callable, Mapping

import numpy as np

from visual_calibration.uvc import (
    TWIN_ADDRESS_FIX,
    CameraSettingsError,
    Uvcc,
    as_location,
    ensure,
    find_device,
    usb_devices,
    wanted,
)

MIN_CAMERAS = 2             # the rig calibration and the hand run need both
BLINK_CONTROL = "absolute_exposure_time"
BLINK_FACTOR = 8            # the exposure divided by this: the camera's own stream drops to ~1/8
BLINK_SETTLE_S = 0.5        # frames this long after a control is set show it
BLINK_MIN_DROP = 0.4        # the blinked stream darkens at least this share of its mean ...
BLINK_MAX_OTHER = 0.15      # ... and every other stream at most this share
HEIGHT_TOL_MM = 60.0        # PnP height (nominal lens) vs the mount's
MIN_CORNERS = 12            # tile corners a camera must see for the tile check
LISTING_TTL_S = 5.0         # a preview reuses the device listing this long (ioreg + system_profiler are slow)
ASSIGN = "python -m visual_calibration.sweep --assign-cameras"


class CameraIdentityError(RuntimeError):
    """A camera missing, not identifiable, or not where config.yaml puts it: nothing is captured."""


class UnknownCamera(LookupError):
    """A camera name the rig does not have (enabled)."""


def match_cameras(devices: Mapping[str, Mapping], usb: list[dict]) -> dict[str, dict]:
    """Each camera's USB device, from its config.yaml uvc.device: by vendor, product and serial;
    by the location as well where the serial does not tell (uvc.find_device), so two cameras with
    one serial need theirs. A camera that reports a serial needs it in config.yaml. Raises
    CameraIdentityError."""
    out = {}
    for c, d in devices.items():
        serial, location = d.get("serial"), as_location(d.get("location"))
        twins = sorted(o for o, e in devices.items() if o != c and e.get("serial") == serial
                       and (e.get("vendor"), e.get("product")) == (d.get("vendor"), d.get("product")))
        if serial is None and location is None:
            raise CameraIdentityError(
                f"camera {c}: no serial; the cameras are told apart by it: set cameras.<c>.uvc.device.serial "
                f"in config.yaml ({ASSIGN})")
        if twins and location is None:
            raise CameraIdentityError(f"cameras {', '.join([c, *twins])} share the serial {serial}: tell them "
                                      f"apart by their USB port ({ASSIGN})")
        try:
            dev = find_device(d["vendor"], d["product"], serial, location, usb)
        except CameraSettingsError as e:
            where = f" at USB location 0x{location:08x}" if location is not None else ""
            raise CameraIdentityError(f"camera {c} (serial {serial}{where}) is not plugged in: {e}"
                                      + (f" (moved to another port? plug it back, or {ASSIGN})" if where else "")) from e
        if serial is None and dev.get("serial"):
            raise CameraIdentityError(f"camera {c} reports the serial {dev['serial']}: set it in config.yaml ({ASSIGN})")
        same = [o for o, x in out.items() if x is dev]
        if same:
            raise CameraIdentityError(f"cameras {same[0]} and {c} are the one camera at USB location "
                                      f"0x{dev.get('location', 0):08x}: is the other one unplugged?")
        out[c] = dev
    return out


def avfoundation_devices(run: Callable = subprocess.run) -> list[dict]:
    """AVFoundation's video devices as system_profiler lists them: {name, unique_id} (opens nothing)."""
    p = run(["system_profiler", "SPCameraDataType", "-json"], capture_output=True, text=True, timeout=30)
    try:
        return [{"name": c.get("_name"), "unique_id": c.get("spcamera_unique-id")}
                for c in json.loads(p.stdout or "{}").get("SPCameraDataType", [])]
    except ValueError:
        return []


def avfoundation_index(dev: Mapping, av: list[dict]) -> int | None:
    """A USB camera's OpenCV index: its place among the video devices sorted by unique id (OpenCV
    4.13's AVFoundation backend sorts them so; the unique id of a USB camera is location + vendor +
    product). To be confirmed on the rig with a third camera plugged in; the blink proves it anyway."""
    uid = f"0x{dev.get('location', 0):x}{dev.get('vendor', 0):04x}{dev.get('product', 0):04x}"
    ordered = sorted(str(c.get("unique_id")) for c in av)
    return next((i for i, u in enumerate(ordered) if u.lower() == uid), None)


def _gray_mean(img: np.ndarray) -> float:
    return float(img[::8, ::8].mean())


class MockCamera:
    """--mock: a flat grey frame at the camera's size, nothing opened; MOCK_FPS frames a second."""

    MOCK_FPS = 30

    def __init__(self, index: int, size: tuple[int, int]):
        self.index, self.size, self.opens, self.frames = index, tuple(size), 1, 0
        self._stopped = False
        self._frame: np.ndarray | None = None

    def still(self, after: float | None = None, timeout: float = 10.0) -> np.ndarray:
        self.frames += 1
        return np.full((self.size[1], self.size[0], 3), 90 + 40 * self.index, np.uint8)

    def latest(self, since: int = 0) -> tuple[int, np.ndarray] | None:
        seq = int(time.monotonic() * self.MOCK_FPS)
        if seq <= since or self._stopped:
            return None
        if self._frame is None:
            self._frame = self.still()
        self.frames += 1
        return seq, self._frame

    def stats(self) -> dict:
        return {"index": self.index, "size": list(self.size), "opens": self.opens, "frames": self.frames, "open": True}

    def close(self) -> None:
        self._stopped = True


def _shared(index: int, size: tuple[int, int]):
    from visual_calibration.capture import SharedCamera
    return SharedCamera.get(index, size)


class RigCameras:
    """Every enabled camera of the rig (rig.active_cameras), opened once, identified, locked.
    rig: a RigConfig (config.yaml is read again from its path at every preflight) or a callable
    returning the current one."""

    def __init__(self, rig, open_camera: Callable | None = None, uvcc: Callable | None = None,
                 devices: Callable[[], list[dict]] | None = None, av_devices: Callable[[], list[dict]] | None = None,
                 mock: bool = False):
        if callable(rig):
            self._load = rig
        else:
            from visual_calibration.rig_config import RigConfig
            self._load = lambda path=rig.path: RigConfig.load(path=path)
        self.rig = None
        self.mock = mock
        self._open_camera = open_camera or (MockCamera if mock else _shared)
        self._uvcc = None if mock else (uvcc or Uvcc.from_config)
        self._devices = devices or usb_devices
        self._av = av_devices or avfoundation_devices
        self._listing: tuple[float, list, list] | None = None
        self.indices: dict[str, int] = {}
        self.cams: dict = {}
        self.verified: dict | None = None
        self._seen: dict = {}
        self.lock = threading.RLock()            # preflight, controls and stills never overlap (a blink)
        self.streams: dict = {}                  # camera -> its preview.PreviewStream, made on first use
        self._streams_lock = threading.Lock()
        self.checking = threading.Event()        # set while a preflight runs: the previews slow down
        self.closed = False                      # close(): nothing opens a camera again

    # ---- config
    @property
    def names(self) -> list[str]:
        return list(self._config().active_cameras)

    def _config(self):
        if self.rig is None:
            self.rig = self._load()
        return self.rig

    def config(self, cam: str) -> dict:
        return self._config().cameras[cam]

    def size(self, cam: str) -> tuple[int, int]:
        return tuple(self.config(cam).get("resolution", (3840, 2160)))

    def device(self, cam: str) -> dict:
        return dict((self.config(cam).get("uvc") or {}).get("device") or {})

    def serial(self, cam: str):
        return self.device(cam).get("serial")

    def controls(self, cam: str) -> Uvcc | None:
        uvc = self.config(cam).get("uvc")
        return self._uvcc(uvc) if self._uvcc is not None and uvc else None

    def _known(self, cam: str) -> None:
        if cam not in self.names:
            raise UnknownCamera(cam)

    # ---- opening
    def _devices_now(self, fresh: bool) -> tuple[list, list]:
        if fresh or self._listing is None or time.monotonic() - self._listing[0] > LISTING_TTL_S:
            try:
                self._listing = (time.monotonic(), self._devices(), self._av())
            except (subprocess.SubprocessError, OSError, ValueError) as e:
                raise CameraIdentityError(f"could not list the cameras: {e}") from e
        return self._listing[1], self._listing[2]

    def resolve(self, fresh: bool = True) -> dict[str, int]:
        """The OpenCV index of every camera, from its serial (and location, match_cameras)."""
        names = self.names
        if self.mock:
            return {c: int(self.config(c).get("index", i)) for i, c in enumerate(names)}
        devices = {c: self.device(c) for c in names}
        unnamed = [c for c, d in devices.items() if not d.get("serial") and d.get("location") is None]
        if unnamed:
            raise CameraIdentityError(
                f"camera {', '.join(unnamed)}: no serial; the cameras are told apart by it: set "
                f"cameras.<c>.uvc.device.serial in config.yaml ({ASSIGN})")
        usb, av = self._devices_now(fresh)
        found = match_cameras(devices, usb)
        out = {}
        for c in names:
            d, dev = devices[c], found[c]
            i = avfoundation_index(dev, av)
            if i is None:
                raise CameraIdentityError(f"camera {c} (serial {d.get('serial')}) is on USB but not among "
                                          f"the Mac's video devices")
            out[c] = i
        if len(set(out.values())) != len(out):
            raise CameraIdentityError(f"two cameras at one index: {out}")
        return out

    def _alive(self, cam) -> bool:
        return not getattr(cam, "_stopped", False)

    def _open(self, fresh: bool) -> None:
        """(Re)open to the resolved indices: a camera keeps its capture while its index holds; one
        at a new index is opened there, and a capture no camera uses any more is closed."""
        if self.closed:
            raise CameraIdentityError("the cameras are closed (the console is shutting down)")
        indices = self.resolve(fresh)
        old = self.cams
        cams = {}
        for c, i in indices.items():
            cam = next((x for x in old.values() if getattr(x, "index", None) == i and self._alive(x)
                        and tuple(getattr(x, "size", self.size(c))) == self.size(c)), None)
            cams[c] = cam if cam is not None else self._open_camera(i, self.size(c))
        for x in old.values():
            if all(x is not y for y in cams.values()):
                x.close()
        if cams != old or indices != self.indices:
            self.verified = None
        self.cams, self.indices = cams, indices

    def open(self) -> dict:
        """Every camera open (the preview's path: the device listing may be a few seconds old)."""
        with self.lock:
            if not self.cams or not all(self._alive(x) for x in self.cams.values()):
                self._open(fresh=False)
            return self.indices

    def _fingerprint(self) -> dict:
        return {c: (id(cam), getattr(cam, "opens", 0)) for c, cam in self.cams.items()}

    @property
    def ok(self) -> bool:
        """A preflight passed and no capture was reopened since."""
        return (self.verified is not None and bool(self.cams) and all(self._alive(x) for x in self.cams.values())
                and self._seen == self._fingerprint())

    def _require(self) -> None:
        if not self.ok:
            raise CameraIdentityError("the cameras are not checked (or one was reopened): run the camera preflight")

    # ---- the checks
    def lock_controls(self, write: bool = True) -> dict:
        """Every camera's UVC controls to config.yaml (uvc.ensure), each camera found by its serial;
        raises CameraIdentityError (no serial, unplugged) or CameraSettingsError."""
        with self.lock:
            if self.mock:
                return {}
            self.resolve(fresh=True)
            return self._ensure(write)

    def _ensure(self, write: bool) -> dict:
        return {c: ensure(self.controls(c), self.config(c)["uvc"], write) for c in self.names}

    def blink(self) -> tuple[dict[str, str], dict]:
        """Which opened stream each camera is: its exposure cut through uvcc (selected by serial), the
        one stream that darkens. {camera: stream}, and every stream's drop per blink."""
        found, drops = {}, {}
        settled = time.monotonic()
        for c in self.names:
            u, want = self.controls(c), wanted(self.config(c).get("uvc") or {}).get(BLINK_CONTROL)
            if u is None or want is None:
                raise CameraIdentityError(f"camera {c}: no uvc {BLINK_CONTROL} in config.yaml, it cannot be told apart")
            base = {s: _gray_mean(cam.still(after=settled)) for s, cam in self.cams.items()}
            u.set(BLINK_CONTROL, max(1, int(want) // BLINK_FACTOR))
            try:
                t = time.monotonic() + BLINK_SETTLE_S
                now = {s: _gray_mean(cam.still(after=t)) for s, cam in self.cams.items()}
            finally:
                u.set(BLINK_CONTROL, want)
                settled = time.monotonic() + BLINK_SETTLE_S
            back = u.export().get(BLINK_CONTROL)
            if back != want:
                raise CameraSettingsError(f"camera {c}: {BLINK_CONTROL} {back} after the blink (want {want})")
            d = drops[c] = {s: round(1.0 - now[s] / max(base[s], 1e-6), 3) for s in self.cams}
            dark = [s for s, v in d.items() if v >= BLINK_MIN_DROP]
            if len(dark) != 1 or any(v > BLINK_MAX_OTHER for s, v in d.items() if s != dark[0]):
                raise CameraIdentityError(f"camera {c}: dimming it (serial {self.serial(c)}) darkened "
                                          f"{'stream ' + ', '.join(dark) if dark else 'no stream'} (drops {d}): "
                                          "a camera missing, or the light changing")
            found[c] = dark[0]
        if sorted(found.values()) != sorted(self.cams):
            raise CameraIdentityError(f"two cameras darkened the same stream: {found}" + self._twin_addresses())
        return found, drops

    def _twin_addresses(self) -> str:
        """Why uvcc may have dimmed one camera for both: cameras sharing vendor, product and USB
        address (what uvcc selects by), from the listing the preflight resolved them with; "" when
        none do."""
        try:
            usb = self._listing[1] if self._listing else []
            found = match_cameras({c: self.device(c) for c in self.names}, usb)
        except (CameraIdentityError, CameraSettingsError, KeyError):
            return ""
        groups: dict[tuple, list[str]] = {}
        for c, d in found.items():
            if d.get("address") is not None:
                groups.setdefault((d.get("vendor"), d.get("product"), d["address"]), []).append(c)
        return "".join(f"; cameras {' and '.join(g)} share USB address {key[2]}: uvcc selects a camera by vendor, "
                       f"product and address only, so its commands for the one reach the other: {TWIN_ADDRESS_FIX}"
                       for key, g in groups.items() if len(g) > 1)

    def tile_check(self, detector, frames: Mapping[str, np.ndarray] | None = None) -> dict:
        """Each camera's height above the plate from PnP on its tiles, against its mount. Needs the tower."""
        from visual_calibration.overlay import camera_model
        from visual_calibration.rig_calibration import Photo, _pnp, _points
        rig = self._config()
        frames = frames or {c: self.cams[c].still() for c in self.names}
        expected = {c: float((rig.nominal_of(c) or {"position": [0, 0, np.nan]})["position"][2]) for c in self.names}
        out = {}
        for c in self.names:
            dets = detector.detect(frames[c])
            n = int(sum(len(d.ids) for d in dets))
            if n < MIN_CORNERS:
                raise CameraIdentityError(f"camera {c} sees {n} tile corners: the tower on the plate, camera {c} "
                                          "plugged in and aimed at it?")
            pose, rms = _pnp(camera_model(rig, cam=c)[0], *_points(detector.obj, Photo(0.0, dets, c, c)))
            h = float(pose.translation[2])
            nearest = min((k for k in expected if np.isfinite(expected[k])), key=lambda k: abs(expected[k] - h), default=c)
            out[c] = {"height_mm": round(h, 1), "expected_mm": expected[c], "tiles": len(dets), "corners": n,
                      "pnp_px": round(rms, 2)}
            if nearest != c or not abs(h - expected[c]) <= HEIGHT_TOL_MM:
                raise CameraIdentityError(
                    f"camera {c} is {h:.0f} mm above the plate, its mount {expected[c]:.0f} mm"
                    + (f": that is camera {nearest}'s height (cameras swapped?)" if nearest != c else ""))
        return out

    def preflight(self, detector=None, write: bool = True) -> dict:
        """From scratch: config.yaml read again, every camera resolved by serial and (re)opened where
        its index changed, the controls locked, which stream is which proven (blink; with `detector`
        and the tower on the plate, also its height). Raises CameraIdentityError / CameraSettingsError."""
        with self.lock:
            self.checking.set()
            try:
                return self._preflight(detector, write)
            finally:
                self.checking.clear()

    def _preflight(self, detector, write: bool) -> dict:
        self.verified = None
        self.rig = self._load()
        names = self.names
        if len(names) < MIN_CAMERAS:
            raise CameraIdentityError(f"{len(names)} camera(s) enabled ({', '.join(names)}): the rig calibration "
                                      f"and the hand run need {MIN_CAMERAS} (cameras.<c>.enabled in config.yaml)")
        self._open(fresh=True)
        report: dict = {"indices": dict(self.indices)}
        if self.mock:
            report["identified_by"] = "mock"
        else:
            report["controls"] = {c: r["set"] for c, r in self._ensure(write).items()}
            found, report["blink"] = self.blink()
            if any(s != c for c, s in found.items()):
                report["reordered"] = {c: s for c, s in found.items() if s != c}
                cams, idx = dict(self.cams), dict(self.indices)
                self.cams = {c: cams[found[c]] for c in names}
                self.indices = {c: idx[found[c]] for c in names}
                report["indices"] = dict(self.indices)
            report["identified_by"] = "serial"
            if detector is not None:
                report["tiles"] = self.tile_check(detector)
        report["at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        self.verified, self._seen = report, self._fingerprint()
        return report

    def tune(self, detector, check: Callable[[], None] | None = None) -> dict:
        """Every camera's focus and exposure tuned on the tower (camera_tune.tune), after a preflight
        proved which camera is which: {camera: what came of it}. The cameras are left at the tuned
        values, not saved; the next preflight sets what the config (and the rig's rig.yaml) says.
        --mock: nothing to tune ({camera: {"tuned": False}})."""
        from visual_calibration import camera_tune
        with self.lock:
            self._require()
            if self.mock:
                return {c: {"tuned": False, "why": "mock cameras have no controls"} for c in self.names}
            out = {}
            for c in self.names:
                u = self.controls(c)
                if u is None:
                    raise CameraSettingsError(f"camera {c}: no uvc block in config.yaml, nothing to tune")
                try:
                    out[c] = {"tuned": True, **camera_tune.tune(u, lambda after, c=c: self.cams[c].still(after=after),
                                                                 detector, self.config(c)["uvc"], check)}
                except camera_tune.TuneError as e:
                    raise CameraIdentityError(f"camera {c} {e}") from e
            return self._checked(out)

    def unverify(self) -> None:
        """The next still needs a preflight again (which sets the controls from the config)."""
        with self.lock:
            self.verified = None

    # ---- stills
    def _checked(self, frames):
        """The frames, if no capture was reopened while they were taken."""
        if self._seen != self._fingerprint():
            self.verified = None
            raise CameraIdentityError("a camera was reopened while the stills were taken: run the camera preflight")
        return frames

    def stills(self, after: float | None = None) -> dict[str, np.ndarray]:
        """A frame from every camera, each captured after `after` (default now)."""
        with self.lock:
            self._require()
            t = time.monotonic() if after is None else after
            return self._checked({c: self.cams[c].still(after=t) for c in self.cams})

    def still(self, cam: str, after: float | None = None) -> np.ndarray:
        with self.lock:
            self._known(cam)
            self._require()
            return self._checked(self.cams[cam].still(after=after))

    def frame(self, cam: str, since=None):
        """The newest frame of `cam` without waiting for another, if newer than `since` (a token
        this returned): (token, frame) or None. Opens the cameras when one is not open; no
        preflight needed (the operator aims by it)."""
        self._known(cam)
        if not self.cams or not all(self._alive(x) for x in self.cams.values()):
            self.open()
        c = self.cams[cam]
        got = c.latest(since[1] if since is not None and since[0] is c else 0)
        return None if got is None else ((c, got[0]), got[1])

    def stream(self, cam: str, busy: Callable[[], bool] | None = None, detect: Callable | None = None):
        """The live preview of `cam` (preview.PreviewStream over frame()), made on first use with
        `busy` (and while a preflight runs) and `detect`, the cameras opened then; asked again, the
        same stream, nothing opened nor locked (its thread opens a camera that went away, and says
        why it cannot in its `error`)."""
        s = self.streams.get(cam)
        if s is not None:
            return s
        from visual_calibration.preview import PreviewStream
        self._known(cam)
        self.open()
        with self._streams_lock:
            if self.closed:
                raise CameraIdentityError("the cameras are closed (the console is shutting down)")
            s = self.streams.get(cam)
            if s is None:
                s = self.streams[cam] = PreviewStream(
                    lambda since: self.frame(cam, since),
                    busy=lambda: self.checking.is_set() or bool(busy and busy()),
                    detect=detect, name=f"preview-{cam}", label=f"camera {cam}")
            return s

    def status(self) -> dict:
        names = self.names
        return {"cameras": [{"name": c, "index": self.indices.get(c), "serial": self.serial(c),
                             "location": self.device(c).get("location"),
                             "resolution": list(self.size(c)),
                             "stats": self.cams[c].stats() if c in self.cams and hasattr(self.cams[c], "stats") else None,
                             "preview": self.streams[c].stats() if c in self.streams else None}
                            for c in names],
                "checked": self.ok, "checking": self.checking.is_set(), "preflight": self.verified, "mock": self.mock}

    def close(self) -> None:
        """The streams stopped and every camera released, for good: nothing opens one again."""
        with self._streams_lock:
            self.closed = True
            streams, self.streams = list(self.streams.values()), {}
        for s in streams:                        # first: a stream asking for a frame would reopen the cameras
            s.close()
        with self.lock:
            for cam in self.cams.values():
                cam.close()
            self.cams, self.verified = {}, None


def encode(img: np.ndarray, fmt: str = "png", quality: int = 95) -> bytes:
    """PNG or JPEG bytes."""
    import cv2
    if fmt in ("jpg", "jpeg"):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    else:
        ok, buf = cv2.imencode(".png", img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not ok:
        raise ValueError(f"could not encode a {fmt}")
    return buf.tobytes()
