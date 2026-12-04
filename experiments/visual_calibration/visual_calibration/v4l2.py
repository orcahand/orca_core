"""The rig cameras on Linux: which /dev/videoN is which USB camera (sysfs), and their UVC controls
through v4l2-ctl (package v4l-utils), in uvcc's names and units, so config.yaml's `uvc:` block,
uvc.ensure and the preflight's blink work as on macOS (uvc.controls_from_config picks this there).

Identification reads sysfs only, nothing is opened: every USB device under /sys/bus/usb/devices
(idVendor, idProduct, serial, busnum, devnum, speed, version; its directory's name is the port path
such as "3-1.2", the device's `location`), and every /sys/class/video4linux/videoN, which lives under
the USB device it belongs to. uvcvideo makes several nodes per camera, numbered by their sysfs
`index`: 0 is the video capture node, the others metadata (and on a BRIO also the infrared stream
with its own metadata). OpenCV's index is that N, opened with cv2.CAP_V4L2.

The controls: v4l2-ctl --list-ctrls / -c on the camera's capture node, found again by serial (and
location) on every call, as uvc.Uvcc looks its USB address up (a replug renumbers the nodes). The
mapping (CONTROLS) follows the uvcvideo driver (drivers/media/usb/uvc/uvc_ctrl.c): the values are
the UVC ones uvcc reads and writes, except auto_exposure_mode (EXPOSURE_MODE). Kernels name the
controls by the V4L2 framework (focus_automatic_continuous ...), older ones by uvcvideo's own
(focus_auto ...): both are looked for. Verified against fakes only, not yet on a BRIO under Linux.
"""
from __future__ import annotations

import os
import re
import shlex
import subprocess
from collections.abc import Callable, Mapping
from pathlib import Path

from visual_calibration.uvc import CameraSettingsError, find_device, location_text

TOOL = os.environ.get("ORCA_V4L2_CTL", "v4l2-ctl")
SYSFS = "/sys"
VIDEO_CLASS = "0e"                  # USB interface class of a UVC camera (sysfs bInterfaceClass)
USB_DEVICE = re.compile(r"\d+-\d+(\.\d+)*")          # a device's sysfs name, its port path ("3-1.2")
LINK_SPEED = {"1.5": 0, "12": 1, "480": 2, "5000": 3, "10000": 4, "20000": 5}   # sysfs speed (Mb/s) -> uvc.SPEEDS

# uvcc name -> its V4L2 control, as recent kernels name it, then as older ones did
CONTROLS = {
    "auto_focus": ("focus_automatic_continuous", "focus_auto"),
    "absolute_focus": ("focus_absolute",),
    "auto_exposure_mode": ("auto_exposure", "exposure_auto"),
    "absolute_exposure_time": ("exposure_time_absolute", "exposure_absolute"),      # 100 µs both
    "auto_exposure_priority": ("exposure_dynamic_framerate", "exposure_auto_priority"),
    "auto_white_balance_temperature": ("white_balance_automatic", "white_balance_temperature_auto"),
    "white_balance_temperature": ("white_balance_temperature",),
    "gain": ("gain",),
    "brightness": ("brightness",),
    "contrast": ("contrast",),
    "saturation": ("saturation",),
    "sharpness": ("sharpness",),
    "backlight_compensation": ("backlight_compensation",),
    "power_line_frequency": ("power_line_frequency",),          # 0 off, 1 50 Hz, 2 60 Hz in both
    "absolute_zoom": ("zoom_absolute",),
}
PAN_TILT = "absolute_pan_tilt"                       # uvcc: [pan, tilt] (arc seconds), one UVC control
PAN_TILT_CONTROLS = ("pan_absolute", "tilt_absolute")             # uvcvideo splits it in two
EXPOSURE_MODE = {1: 1, 2: 0, 4: 2, 8: 3}     # UVC bitmask (1 manual, 2 auto, 4 shutter, 8 aperture prio) -> V4L2 menu
_LINE = re.compile(r"^\s*(\w+)(?:\s+0x[0-9a-fA-F]+)?\s+\((\w+)\)\s*:(.*)$")
_FAILED = re.compile(r"failed|error|unknown control", re.I)


def _read(path: Path) -> str | None:
    try:
        return path.read_text().strip()
    except OSError:
        return None


def _bcd(version: str | None) -> int | None:
    """sysfs `version` (" 3.20") as bcdUSB (0x320)."""
    try:
        major, minor = version.split(".")
        return int(major) * 0x100 + int(minor, 16)
    except (AttributeError, ValueError):
        return None


def _capture_nodes(root: Path) -> dict[Path, int]:
    """Each USB device directory (resolved) -> N of its capture node /dev/videoN (sysfs index 0)."""
    out = {}
    base = root / "class" / "video4linux"
    found = {int(m.group(1)): v for v in (base.iterdir() if base.is_dir() else ())
             if (m := re.fullmatch(r"video(\d+)", v.name))}
    for n, v in sorted(found.items()):
        if _read(v / "index") != "0":
            continue
        usb = next((p for p in v.resolve().parents if USB_DEVICE.fullmatch(p.name) and (p / "idVendor").is_file()), None)
        if usb is not None:
            out.setdefault(usb, n)
    return out


def usb_devices(root: str | Path | None = None) -> list[dict]:
    """Every USB device in sysfs, as uvc.usb_devices lists them on macOS: {name, vendor, product,
    serial, location (the port path), bus, devnum, speed (uvc.SPEEDS), bcd_usb, video (has a video
    interface)}, and for a camera with a capture node its `video_index` N and `node` /dev/videoN.
    No `address`: the controls select a camera by its node, not by USB address."""
    root = Path(root or SYSFS)
    nodes = _capture_nodes(root)
    base = root / "bus" / "usb" / "devices"
    out = []
    for entry in sorted(base.iterdir()) if base.is_dir() else []:
        real = entry.resolve()
        vendor, product = _read(real / "idVendor"), _read(real / "idProduct")
        if not USB_DEVICE.fullmatch(entry.name) or vendor is None or product is None:
            continue
        d = {"name": _read(real / "product") or entry.name, "vendor": int(vendor, 16), "product": int(product, 16),
             "location": entry.name}
        serial, speed, bcd = _read(real / "serial"), _read(real / "speed"), _bcd(_read(real / "version"))
        if serial:
            d["serial"] = serial
        for key, f in (("bus", "busnum"), ("devnum", "devnum")):
            if (_read(real / f) or "").isdigit():
                d[key] = int(_read(real / f))
        if speed in LINK_SPEED:
            d["speed"] = LINK_SPEED[speed]
        if bcd is not None:
            d["bcd_usb"] = bcd
        d["video"] = any(_read(i / "bInterfaceClass") == VIDEO_CLASS for i in real.glob(f"{entry.name}:*"))
        if real in nodes:
            d["video_index"], d["node"] = nodes[real], f"/dev/video{nodes[real]}"
        out.append(d)
    return out


def parse_ctrls(text: str) -> dict[str, dict]:
    """v4l2-ctl --list-ctrls: {name: {type, min, max, step, default, value, flags}} (what each line has)."""
    out = {}
    for line in text.splitlines():
        m = _LINE.match(line)
        if not m:
            continue
        c: dict = {"type": m.group(2)}
        for k, v in re.findall(r"(\w+)=(-?(?:0x[0-9a-fA-F]+|\d+))", m.group(3)):
            c[k] = int(v, 16) if v.lower().startswith("0x") else int(v)
        flags = re.search(r"flags=(\S+)", m.group(3))
        c["flags"] = flags.group(1).split(",") if flags else []
        out[m.group(1)] = c
    return out


def _pick(ctrls: Mapping[str, dict], names: tuple[str, ...]) -> str | None:
    return next((n for n in names if n in ctrls), None)


def _rounded(c: Mapping | None, value):
    """The value uvcvideo sets for an integer control: rounded to the camera's step, clamped (uvc_ctrl_set)."""
    if c is None or c.get("type") != "int" or "min" not in c or "max" not in c:
        return value
    lo, hi, step, v = c["min"], c["max"], max(1, c.get("step", 1)), int(value)
    return lo if v < lo else min(hi, lo + (v - lo + step // 2) // step * step)


class V4l2Controls:
    """uvc.Uvcc's interface on Linux: export() and set(control, value) in uvcc's names and units,
    and held(want), the values the driver will hold (it rounds to the camera's step)."""

    def __init__(self, vendor: int, product: int, serial: str | None = None, location: str | None = None,
                 tool: str = TOOL, run: Callable = subprocess.run, devices: Callable[[], list[dict]] | None = None):
        self.vendor, self.product, self.serial, self.location = int(vendor), int(product), serial, location
        self.tool, self.run = tool, run
        self.devices = devices or usb_devices

    @classmethod
    def from_config(cls, uvc: Mapping, **kw) -> V4l2Controls:
        d = uvc["device"]
        return cls(d["vendor"], d["product"], serial=d.get("serial"), location=d.get("location"), **kw)

    def _who(self) -> str:
        return f"{self.vendor:04x}:{self.product:04x}" + (f" serial {self.serial}" if self.serial is not None else "") + \
            (f" location {location_text(self.location)}" if self.location is not None else "")

    def node(self) -> str:
        """The camera's capture node now, found by serial (and location) in sysfs."""
        dev = find_device(self.vendor, self.product, self.serial, self.location, self.devices())
        if not dev.get("node"):
            raise CameraSettingsError(f"camera {self._who()} is on USB but has no video capture node "
                                      "(uvcvideo not loaded? v4l2-ctl --list-devices)")
        return dev["node"]

    def _call(self, node: str, *args, strict: bool = False) -> str:
        """v4l2-ctl on `node`; strict (a set): its stderr naming a failure fails too."""
        cmd = [*shlex.split(self.tool), "-d", node, *map(str, args)]
        try:
            p = self.run(cmd, capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.SubprocessError) as e:
            raise CameraSettingsError(f"{' '.join(cmd)}: {e}") from e
        if p.returncode or (strict and _FAILED.search(p.stderr or "")):
            raise CameraSettingsError(f"v4l2-ctl {' '.join(map(str, args))} on {node}: "
                                      f"{(p.stderr or p.stdout or f'exit {p.returncode}').strip()[-300:]}")
        return p.stdout

    def _ctrls(self, node: str | None = None) -> tuple[str, dict[str, dict]]:
        node = node or self.node()
        return node, parse_ctrls(self._call(node, "--list-ctrls"))

    def export(self) -> dict:
        _, ctrls = self._ctrls()
        out = {}
        for name, v4l2 in CONTROLS.items():
            n = _pick(ctrls, v4l2)
            if n is not None and "value" in ctrls[n]:
                v = ctrls[n]["value"]
                out[name] = next((u for u, k in EXPOSURE_MODE.items() if k == v), v) if name == "auto_exposure_mode" else v
        if all("value" in ctrls.get(n, {}) for n in PAN_TILT_CONTROLS):
            out[PAN_TILT] = [ctrls[n]["value"] for n in PAN_TILT_CONTROLS]
        return out

    def _missing(self, control: str, names, node: str) -> CameraSettingsError:
        return CameraSettingsError(f"camera {self._who()} ({node}) has no V4L2 control {' / '.join(names)} for "
                                   f"uvc {control} (v4l2-ctl -d {node} --list-ctrls)")

    def set(self, control: str, value) -> None:
        node, ctrls = self._ctrls()
        if control == PAN_TILT:
            if any(n not in ctrls for n in PAN_TILT_CONTROLS):
                raise self._missing(control, PAN_TILT_CONTROLS, node)
            pairs = list(zip(PAN_TILT_CONTROLS, (int(v) for v in value)))
        elif control in CONTROLS:
            n = _pick(ctrls, CONTROLS[control])
            if n is None:
                raise self._missing(control, CONTROLS[control], node)
            if control == "auto_exposure_mode" and int(value) not in EXPOSURE_MODE:
                raise CameraSettingsError(f"uvc auto_exposure_mode {value}: one of {sorted(EXPOSURE_MODE)}")
            pairs = [(n, EXPOSURE_MODE[int(value)] if control == "auto_exposure_mode" else int(value))]
        else:
            raise CameraSettingsError(f"uvc {control}: no V4L2 control is known for it (v4l2.CONTROLS)")
        self._call(node, "-c", ",".join(f"{n}={v}" for n, v in pairs), strict=True)

    def held(self, want: Mapping) -> dict:
        """`want` as the camera will hold it: uvcvideo rounds an integer control to the camera's step
        (a BRIO's focus moves in 5s: 52 is held as 50), where uvcc hands the camera the value as it is."""
        _, ctrls = self._ctrls()
        out = dict(want)
        for k, v in want.items():
            if k == PAN_TILT and isinstance(v, (list, tuple)):
                out[k] = [_rounded(ctrls.get(n), x) for n, x in zip(PAN_TILT_CONTROLS, v)]
            elif k in CONTROLS:
                n = _pick(ctrls, CONTROLS[k])
                out[k] = _rounded(ctrls.get(n) if n else None, v)
        return out
