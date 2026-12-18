"""The camera's UVC controls (focus, exposure, gain, white balance) through uvcc,
and the check a sweep runs before the motor moves: the controls as in
config.yaml camera.uvc, then one frame against the stored reference.

OpenCV on macOS cannot read or set these; uvcc (node, ``npx uvcc``) talks UVC
over USB. Units are uvcc's: exposure in 100 µs, auto_exposure_mode 1 = manual.

Two cameras of one model (two BRIOs): uvcc tells them apart by USB address only, and that
changes on every replug, so config.yaml names each by its serial number (or USB location,
the port); the address is looked up in the IORegistry (`usb_devices`) before each call.
"""
from __future__ import annotations

import json
import os
import re
import shlex
import subprocess
import time
from collections.abc import Callable, Mapping

import numpy as np

TOOL = os.environ.get("ORCA_UVCC", "npx --yes uvcc@8.0.0")
AUTO_FLAGS = ("auto_focus", "auto_exposure_mode", "auto_exposure_priority", "auto_white_balance_temperature")
OVERRIDDEN_BY = {"absolute_focus": ("auto_focus", 0), "absolute_exposure_time": ("auto_exposure_mode", 1),
                 "white_balance_temperature": ("auto_white_balance_temperature", 0)}
CLIP_LEVEL = 250
FOCUS_APPROACH = 20            # the lens has hysteresis: always come to the focus from below
SETTLE_S = 1.5                 # after a change: the lens travels and exposure settles before frames are good


class CameraSettingsError(RuntimeError):
    pass


def usb_devices(run: Callable = subprocess.run) -> list[dict]:
    """Every USB device in the IORegistry: {name, vendor, product, serial, location, address,
    link_bps, bcd_usb} (macOS; location = locationID, the port; address = the USB address uvcc
    selects by; link_bps = the negotiated link, 480e6 on USB 2; bcd_usb = 0x210 when a USB 3
    device came up as USB 2)."""
    p = run(["ioreg", "-p", "IOUSB", "-l", "-w0"], capture_output=True, text=True, timeout=20)
    out, cur = [], None
    for line in p.stdout.splitlines():
        m = re.search(r"\+-o (.+?)@[0-9a-fA-F]+\s+<class IOUSBHostDevice", line)
        if m:
            cur = {"name": m.group(1)}
            out.append(cur)
            continue
        if "+-o " in line:
            cur = None
            continue
        m = re.search(r'"(idVendor|idProduct|USB Serial Number|locationID|USB Address|UsbLinkSpeed|bcdUSB)" = (.+)$', line)
        if cur is not None and m:
            key = {"idVendor": "vendor", "idProduct": "product", "USB Serial Number": "serial",
                   "locationID": "location", "USB Address": "address", "UsbLinkSpeed": "link_bps",
                   "bcdUSB": "bcd_usb"}[m.group(1)]
            v = m.group(2).strip().strip('"')
            cur[key] = v if key == "serial" else int(v)
    return out


def find_device(vendor: int, product: int, serial: str | None = None, location: int | str | None = None,
                devices: list[dict] | None = None) -> dict:
    """The one device of this model with that serial / location; one of the model without either."""
    devs = [d for d in (usb_devices() if devices is None else devices)
            if d.get("vendor") == int(vendor) and d.get("product") == int(product)]
    if serial is not None:
        devs = [d for d in devs if str(d.get("serial")) == str(serial)]
    if location is not None:
        loc = int(location, 0) if isinstance(location, str) else int(location)
        devs = [d for d in devs if d.get("location") == loc]
    if len(devs) != 1:
        want = f"{vendor:04x}:{product:04x}" + (f" serial {serial}" if serial is not None else "") + \
            (f" location {location}" if location is not None else "")
        raise CameraSettingsError(f"{len(devs)} USB cameras match {want}" +
                                  ("; set device.serial per camera in config.yaml" if len(devs) > 1 else ""))
    return devs[0]


def avfoundation_ids(run: Callable = subprocess.run) -> list[str]:
    """The unique ids of the video devices AVFoundation lists (system_profiler, opens nothing)."""
    p = run(["system_profiler", "SPCameraDataType", "-json"], capture_output=True, text=True, timeout=30)
    try:
        return [str(c.get("spcamera_unique-id")) for c in json.loads(p.stdout or "{}").get("SPCameraDataType", [])]
    except ValueError:
        return []


def unique_id(device: Mapping) -> str:
    """A USB camera's AVFoundation unique id: location + vendor + product, hex."""
    return f"0x{int(device.get('location', 0)):x}{int(device['vendor']):04x}{int(device['product']):04x}"


def opencv_index(device: Mapping, run: Callable = subprocess.run, devices: list[dict] | None = None,
                 av_ids: list[str] | None = None) -> int:
    """The OpenCV (AVFoundation) index of the camera config.yaml names by cameras.<c>.uvc.device.
    OpenCV numbers the devices by their unique ids, sorted, so the index follows the USB port,
    not the plug-in order; the serial picks the port."""
    d = find_device(device["vendor"], device["product"], device.get("serial"), device.get("location"),
                    usb_devices(run) if devices is None else devices)
    ids = sorted(avfoundation_ids(run) if av_ids is None else av_ids)
    uid = unique_id(d).lower()
    for k, i in enumerate(ids):
        if i.lower() == uid:
            return k
    raise CameraSettingsError(f"camera {d.get('serial') or uid} is on USB but not a video device "
                              f"(AVFoundation lists {ids})")


def camera_index(cam: Mapping, **kw) -> int:
    """cameras.<c>.index: a number pins the OpenCV index; `auto` (or none) resolves it from uvc.device."""
    index = cam.get("index", "auto")
    if index is None or str(index) == "auto":
        return opencv_index(cam["uvc"]["device"], **kw)
    return int(index)


BUS_FILTER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "uvcc_bus.cjs")


def location_path(location: int) -> tuple[int, list[int]]:
    """macOS locationID -> (bus, port path): 0xBBPPPP00, one nibble per hub level, 0 ends it."""
    ports = []
    for shift in range(20, -1, -4):
        p = (location >> shift) & 0xF
        if not p:
            break
        ports.append(p)
    return location >> 24, ports


def bus_filter(location: int) -> dict:
    """The environment that makes uvcc see only the device at this location (uvcc_bus.cjs): an
    address is unique per bus only, so two same-model cameras on two buses share address 1."""
    bus, ports = location_path(location)
    preload = f'--require "{BUS_FILTER}"'          # NODE_OPTIONS takes double quotes
    return {"ORCA_UVC_BUS": str(bus), "ORCA_UVC_PORTS": ".".join(map(str, ports)),
            "NODE_OPTIONS": f"{os.environ.get('NODE_OPTIONS', '')} {preload}".strip()}


class Uvcc:
    def __init__(self, vendor: int, product: int, tool: str = TOOL, run: Callable = subprocess.run,
                 serial: str | None = None, location: int | str | None = None, address: int | None = None,
                 devices: Callable[[], list[dict]] | None = None):
        self.vendor, self.product, self.tool, self.run = int(vendor), int(product), tool, run
        self.serial, self.location, self.address = serial, location, address
        self.devices = devices or (lambda: usb_devices(run))

    @classmethod
    def from_config(cls, uvc: Mapping, **kw) -> Uvcc:
        d = uvc["device"]
        return cls(d["vendor"], d["product"], serial=d.get("serial"), location=d.get("location"),
                   address=d.get("address"), **kw)

    def _device(self) -> dict | None:
        """The USB device to select: looked up from the serial / location before every call (a
        replug changes its address), or None (an address given, or the only camera of the model)."""
        if self.address is not None or (self.serial is None and self.location is None):
            return None
        return find_device(self.vendor, self.product, self.serial, self.location, self.devices())

    def _call(self, *args) -> str:
        d = self._device()
        address = self.address if d is None else d["address"]
        cmd = [*shlex.split(self.tool), "--vendor", str(self.vendor), "--product", str(self.product),
               *(["--address", str(address)] if address is not None else []), *map(str, args)]
        env = None
        if d is not None and d.get("location") is not None:
            env = {**os.environ, **bus_filter(int(d["location"]))}
        p = self.run(cmd, capture_output=True, text=True, timeout=60, **({"env": env} if env else {}))
        if p.returncode:
            raise CameraSettingsError(f"uvcc {' '.join(map(str, args))}: {(p.stderr or p.stdout).strip()[-300:]}")
        return p.stdout

    def export(self) -> dict:
        return json.loads(self._call("export"))

    def set(self, control: str, value) -> None:
        self._call("set", control, *(value if isinstance(value, list) else [value]))


def wanted(uvc: Mapping) -> dict:
    """The controls to hold, auto flags first; values an auto flag overrides are left out."""
    want = {k: v for k, v in uvc.items() if k != "device"}
    want = {**{k: want[k] for k in AUTO_FLAGS if k in want}, **{k: v for k, v in want.items() if k not in AUTO_FLAGS}}
    return {k: v for k, v in want.items()
            if k not in OVERRIDDEN_BY or want.get(OVERRIDDEN_BY[k][0], OVERRIDDEN_BY[k][1]) == OVERRIDDEN_BY[k][1]}


def differences(want: Mapping, have: Mapping) -> dict:
    return {k: (v, have.get(k)) for k, v in want.items() if have.get(k) != v}


def ensure(cam: Uvcc, uvc: Mapping, write: bool = True, sleep: Callable[[float], None] | None = None) -> dict:
    """Read the controls; set the ones that differ (auto flags first); read them back.
    Raises before anything moves if they still differ (or differ at all with write=False)."""
    want = wanted(uvc)
    before = cam.export()
    diff = differences(want, before)
    if diff and write:
        for k in diff:
            if k == "absolute_focus":
                cam.set(k, max(0, want[k] - FOCUS_APPROACH))
            cam.set(k, want[k])
    if diff and write:
        (sleep or time.sleep)(SETTLE_S)
    after = cam.export() if diff and write else before
    left = differences(want, after)
    if left:
        raise CameraSettingsError("camera controls differ from config.yaml camera.uvc: "
                                  + ", ".join(f"{k} {h} (want {w})" for k, (w, h) in left.items()))
    return {"before": before, "set": {k: w for k, (w, _) in diff.items()} if write else {}, "after": after}


def frame_stats(gray: np.ndarray, detections, obj, letters: Mapping | None = None) -> dict:
    """Per tile: sharpness (Laplacian variance), scale (px per square), corners, clipped share;
    and the brightness over all tiles."""
    import cv2
    lap = cv2.Laplacian(gray, cv2.CV_64F)
    sp = obj.spec
    lo, (w, h) = sp.margin, (sp.squares[0] * sp.square_size, sp.squares[1] * sp.square_size)
    region = np.array([[[lo, lo], [lo + w, lo], [lo + w, lo + h], [lo, lo + h]]], float)
    tiles, values = {}, []
    for d in detections:
        H, _ = cv2.findHomography(sp.corners[d.ids][:, :2], d.uv)
        if H is None:
            continue
        quad = cv2.perspectiveTransform(region, H)[0]
        poly = quad.astype(np.int32)
        mask = np.zeros(gray.shape, np.uint8)
        cv2.fillPoly(mask, [poly], 1)
        m = mask.astype(bool)
        px = gray[m]
        values.append(px)
        tiles[(letters or {}).get(d.tile, d.tile)] = {
            "sharpness": float(lap[m].var()), "scale": float(sp.square_size * np.sqrt(cv2.contourArea(quad.astype(np.float32)) / (w * h))),
            "corners": len(d.ids), "clipped": float((px >= CLIP_LEVEL).mean())}
    px = np.concatenate(values) if values else gray.ravel()
    return {"tiles": tiles, "brightness": float(px.mean()), "clipped": float((px >= CLIP_LEVEL).mean())}


def tune_focus(cam: Uvcc, grab: Callable[[], np.ndarray], detector, values, settle_s: float = 1.0,
               letters: Mapping | None = None, sleep: Callable[[float], None] | None = None) -> dict:
    """Step absolute_focus up through `values` (always from below: the lens has hysteresis), one
    frame each; per tile its sharpness relative to that tile's best over the sweep. The best focus
    is the one whose worst tile is sharpest (all tiles balanced), ties to the higher mean. Leaves
    the camera at that focus. Scored: the tiles of the frame with the most corners (a tile not
    found in a frame counts as 0 there)."""
    import time
    sleep = sleep or time.sleep
    values = sorted(int(v) for v in values)
    cam.set("auto_focus", 0)
    cam.set("absolute_focus", max(0, values[0] - FOCUS_APPROACH))
    rows = []
    for v in values:
        cam.set("absolute_focus", v)
        sleep(settle_s)
        gray = grab()
        gray = gray if gray.ndim == 2 else gray.mean(2).astype(np.uint8)
        stats = frame_stats(gray, detector.detect(gray), detector.obj, letters)
        rows.append({"focus": v, "tiles": {k: t["sharpness"] for k, t in stats["tiles"].items()},
                     "corners": sum(t["corners"] for t in stats["tiles"].values())})
    seen = {}
    for r in rows:
        for k in r["tiles"]:
            seen[k] = seen.get(k, 0) + 1
    clearest = max(rows, key=lambda r: r["corners"])           # far out of focus, tiles drop out
    tiles = sorted(k for k in clearest["tiles"] if seen[k] >= min(3, len(rows)))
    if not tiles:
        raise CameraSettingsError("focus: no tile seen in the sweep")
    best = {k: max(r["tiles"].get(k, 0.0) for r in rows) for k in tiles}
    for r in rows:
        rel = [r["tiles"].get(k, 0.0) / best[k] for k in tiles]
        r["worst"], r["mean"] = round(min(rel), 3), round(float(np.mean(rel)), 3)
    pick = max(rows, key=lambda r: (r["worst"], r["mean"]))
    cam.set("absolute_focus", max(0, pick["focus"] - FOCUS_APPROACH))
    cam.set("absolute_focus", pick["focus"])
    return {"focus": pick["focus"], "worst": pick["worst"], "mean": pick["mean"], "tiles": tiles, "sweep": rows}


def compare(stats: Mapping, ref: Mapping, tolerance: float = 0.25, max_clipped: float = 0.01) -> list[str]:
    """What is off against the reference frame (same stop): tiles missing, sharpness, scale
    (focus breathing), brightness, clipping."""
    problems = []
    if stats["clipped"] > max_clipped:
        problems.append(f"{100 * stats['clipped']:.1f}% of the tile pixels clipped (max {100 * max_clipped:g}%)")
    if abs(stats["brightness"] / ref["brightness"] - 1) > tolerance:
        problems.append(f"brightness {stats['brightness']:.0f}, reference {ref['brightness']:.0f}")
    for k, r in ref["tiles"].items():
        s = stats["tiles"].get(k)
        if s is None:
            problems.append(f"tile {k} not found")
            continue
        if s["sharpness"] < (1 - tolerance) * r["sharpness"]:
            problems.append(f"tile {k} sharpness {s['sharpness']:.0f}, reference {r['sharpness']:.0f}")
        if abs(s["scale"] / r["scale"] - 1) > 0.01:
            problems.append(f"tile {k} scale {s['scale']:.2f} px, reference {r['scale']:.2f} (focus moved?)")
    return problems
