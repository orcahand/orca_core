"""Which USB camera is which rig camera, written into the rig's own rig.yaml so nobody edits it by
hand (``python -m visual_calibration.sweep --assign-cameras``).

The plugged-in USB cameras come from the IORegistry (ioreg) and AVFoundation's list
(system_profiler), on Linux from sysfs (visual_calibration.v4l2); nothing is opened. Each rig
camera gets its USB vendor, product and serial in ``cameras.<c>.uvc.device``, and its USB location
(the port) when two cameras report the same serial (rig_cameras.match_cameras). Which camera is A and which B cannot be known from USB: the
assignment is a guess until orca-ui's "Check cameras" (with the tower on the plate) proves each
camera's height matches its mount, or refuses it; ``--swap`` then trades the two.

The camera identity is this rig's, not the design's: it goes into the rig's own
``rig.yaml`` (rig_config.RigConfig.save_local), the tracked config.yaml untouched.
"""
from __future__ import annotations

import re
import subprocess
from collections.abc import Callable, Mapping

from visual_calibration.uvc import SPEEDS, as_location, location_text, on_linux, usb_devices

VIDEO_CLASS = 14            # USB interface class of a UVC camera
TUNED_FOR = {"vendor": 0x046D, "product": 0x085E, "name": "Logitech BRIO"}   # config.yaml's resolution and controls
SWAP = "python -m visual_calibration.sweep --assign-cameras --swap"


class AssignError(RuntimeError):
    pass


def untuned(devices: Mapping[str, Mapping]) -> list[str]:
    """The camera models (vvvv:pppp) among `devices` that config.yaml is not tuned for."""
    return sorted({f"{int(d['vendor']):04x}:{int(d['product']):04x}" for d in devices.values()
                   if (int(d["vendor"]), int(d["product"])) != (TUNED_FOR["vendor"], TUNED_FOR["product"])})


def untuned_message(models: list[str]) -> str:
    return (f"config.yaml is tuned for {TUNED_FOR['name']}; these cameras ({', '.join(models)}) are untested: "
            "resolution and UVC controls must be adapted")


def video_locations(run: Callable = subprocess.run) -> set[int]:
    """USB locations of the devices with a video interface (UVC), from the IORegistry (opens nothing);
    on Linux from sysfs."""
    if on_linux():
        return {d["location"] for d in usb_devices(run) if d.get("video")}
    p = run(["ioreg", "-r", "-c", "IOUSBHostInterface", "-l", "-w0"], capture_output=True, text=True, timeout=20)
    found, node = set(), None

    def done(n):
        if n and n.get("class") == VIDEO_CLASS and n.get("location") is not None:
            found.add(n["location"])
    for line in (p.stdout or "").splitlines():
        if "+-o " in line:
            done(node)
            node = {} if "<class IOUSBHostInterface" in line else None
            continue
        m = re.search(r'"(bInterfaceClass|locationID)" = (\d+)', line)
        if node is not None and m:
            node["class" if m.group(1) == "bInterfaceClass" else "location"] = int(m.group(2))
    done(node)
    return found


def usb_cameras(run: Callable = subprocess.run, usb: list[dict] | None = None, video: set[int] | None = None,
                av: list[dict] | None = None) -> list[dict]:
    """The plugged-in USB cameras, by location (the port): a USB device with a video interface or
    among AVFoundation's video devices, with its OpenCV index (avfoundation_index) and link speed."""
    from visual_calibration.rig_cameras import avfoundation_devices, avfoundation_index
    usb = usb_devices(run) if usb is None else usb
    video = video_locations(run) if video is None else video
    av = avfoundation_devices(run) if av is None else av
    out = []
    for d in usb:
        i = avfoundation_index(d, av)
        if d.get("location") in video or i is not None:
            out.append({**d, "avfoundation_index": i, "link": SPEEDS.get(d.get("speed"))})
    return sorted(out, key=lambda d: d.get("location", 0))


def describe(d: Mapping) -> str:
    serial = f"serial {d['serial']}" if d.get("serial") else "no serial"
    return (f"{d.get('name', '?')}  {d.get('vendor', 0):04x}:{d.get('product', 0):04x}  {serial}  "
            f"location {location_text(d.get('location', 0))}  {d.get('link') or 'speed unknown'}")


def plan(cameras: list[dict], names: list[str], picks: list[int] | None = None) -> dict[str, dict]:
    """The uvc.device of each rig camera: the listed cameras in order (picks: their 1-based numbers,
    one per rig camera), the location kept only where serials collide or a camera has none."""
    if picks:
        if len(picks) != len(names) or len(set(picks)) != len(picks):
            raise AssignError(f"give one listed camera per rig camera ({', '.join(names)}), each once")
        bad = [n for n in picks if not 1 <= n <= len(cameras)]
        if bad:
            raise AssignError(f"no camera {bad[0]}: {len(cameras)} listed")
        chosen = [cameras[n - 1] for n in picks]
    elif len(cameras) == len(names):
        chosen = list(cameras)
    else:
        raise AssignError(f"{len(cameras)} USB camera(s) plugged in, the rig has {len(names)} "
                          f"({', '.join(names)})" + ("; pick them by number: --assign-cameras "
                                                     + " ".join(str(i + 1) for i in range(len(names)))
                                                     if len(cameras) > len(names) else ""))
    def key(d):
        return int(d["vendor"]), int(d["product"]), d.get("serial") or None
    out = {}
    for c, d in zip(names, chosen):
        vendor, product, serial = key(d)
        out[c] = {"vendor": vendor, "product": product, "serial": serial}
        if serial is None or any(key(o) == key(d) for o in cameras if o is not d):
            out[c]["location"] = as_location(d["location"])
    return out


def write_devices(rig, devices: Mapping[str, Mapping]) -> str:
    """Each camera's cameras.<c>.uvc.device into the rig's rig.yaml (a location only where one is
    needed, else none). Returns the file."""
    from visual_calibration.rig_config import RigConfigError
    keys = ("vendor", "product", "serial", "location")
    try:
        return rig.save_local({"cameras": {c: {"uvc": {"device": {k: d.get(k) for k in keys}}}
                                           for c, d in devices.items()}})
    except RigConfigError as e:
        raise AssignError(f"nothing written: {e}") from e


def swap(rig, names: list[str]) -> dict[str, dict]:
    """Trade the two cameras' USB identities (after Check cameras found them swapped)."""
    if len(names) != 2:
        raise AssignError(f"--swap trades two cameras, the rig has {len(names)} enabled ({', '.join(names)})")
    have = {c: dict((rig.cameras[c].get("uvc") or {}).get("device") or {}) for c in names}
    if any(have[c].get("vendor") is None or (have[c].get("serial") is None and have[c].get("location") is None)
           for c in names):
        raise AssignError("a camera has no uvc.device serial yet: run --assign-cameras first")
    a, b = names
    devices = {a: have[b], b: have[a]}
    write_devices(rig, devices)
    return devices


def assign(rig, picks: list[int] | None = None, do_swap: bool = False, run: Callable = subprocess.run,
           cameras: list[dict] | None = None) -> list[str]:
    """Assign (or swap) the rig's enabled cameras in its rig.yaml; the lines to print."""
    names = list(rig.active_cameras)
    if do_swap:
        devices = swap(rig, names)
        lines = [f"Swapped in {rig.local_path}:"]
    else:
        cameras = usb_cameras(run) if cameras is None else cameras
        lines = [f"USB cameras ({'sysfs' if on_linux() else 'ioreg'}; nothing opened):"]
        lines += [f"  {i}  {describe(d)}" for i, d in enumerate(cameras, 1)] or ["  none"]
        try:
            devices = plan(cameras, names, picks)
        except AssignError as e:
            raise AssignError("\n".join([*lines, f"Nothing written: {e}"])) from None
        lines.append(f"Wrote {write_devices(rig, devices)}:")
        models = untuned(devices)
        if models:
            lines[:0] = ["", "!" * 72, f"WARNING: {untuned_message(models)}.", "!" * 72, ""]
    for c, d in devices.items():
        where = f", port {location_text(d['location'])}" if d.get("location") is not None else ""
        lines.append(f"  camera {c} = {d['vendor']:04x}:{d['product']:04x} serial {d.get('serial')}{where}")
    if any(d.get("location") is not None for d in devices.values()):
        lines.append("These cameras report the same serial (or none), so each is known by its USB port: keep "
                     "it plugged into that port; after moving one, run --assign-cameras again.")
    lines.append("Which camera is A and which is B is a guess: USB cannot tell how they are mounted. In orca-ui › "
                 "Setup › Visual calibration, with the tower on the plate, \"Check cameras\" proves it (each "
                 "camera's height must match its mount) or refuses with \"cameras swapped?\". Then run")
    lines.append(f"  {SWAP}")
    lines.append("and Check cameras again. This writes the rig's own rig.yaml; the checkout's config.yaml is "
                 "left as it is.")
    return lines
