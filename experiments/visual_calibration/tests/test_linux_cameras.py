"""The rig's cameras on Linux, on fakes only: a sysfs tree (two BRIOs, each with its capture,
metadata and infrared nodes, beside a platform codec's node) and a v4l2-ctl that holds the controls
as uvcvideo does (rounded to the camera's step; an exposure refused while auto exposure is on),
in the kernel's recent control names or its older ones. The cameras are found by serial (by port
path when the serials are equal), the controls go through V4L2 in uvcc's names and units, the
preflight's blink proves which stream is which; on macOS nothing of it is used."""
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from visual_calibration import camera_assign as ca
from visual_calibration import rig_cameras as rc
from visual_calibration import uvc, v4l2
from visual_calibration.rig_cameras import RigCameras, avfoundation_devices, avfoundation_index
from visual_calibration.rig_config import RigConfig, get_rig_path
from visual_calibration.uvc import CameraSettingsError, Uvcc, controls_from_config, ensure
from visual_calibration.v4l2 import V4l2Controls

pytestmark = pytest.mark.usefixtures("linux")          # each test that models the Mac says so itself

BRIO = {"vendor": 0x046D, "product": 0x085E}
# a BRIO's controls under uvcvideo: (recent name, older name, type, min, max, step, default)
BRIO_CTRLS = [("brightness", None, "int", 0, 255, 1, 128), ("contrast", None, "int", 0, 255, 1, 128),
              ("saturation", None, "int", 0, 255, 1, 128),
              ("white_balance_automatic", "white_balance_temperature_auto", "bool", 0, 1, 1, 1),
              ("gain", None, "int", 0, 255, 1, 0), ("power_line_frequency", None, "menu", 0, 2, 1, 2),
              ("white_balance_temperature", None, "int", 2000, 7500, 10, 4000),
              ("sharpness", None, "int", 0, 255, 1, 128), ("backlight_compensation", None, "int", 0, 1, 1, 1),
              ("auto_exposure", "exposure_auto", "menu", 0, 3, 1, 3),
              ("exposure_time_absolute", "exposure_absolute", "int", 3, 2047, 1, 250),
              ("exposure_dynamic_framerate", "exposure_auto_priority", "bool", 0, 1, 1, 1),
              ("pan_absolute", None, "int", -36000, 36000, 3600, 0), ("tilt_absolute", None, "int", -36000, 36000, 3600, 0),
              ("focus_absolute", None, "int", 0, 255, 5, 0),
              ("focus_automatic_continuous", "focus_auto", "bool", 0, 1, 1, 1),
              ("zoom_absolute", None, "int", 100, 500, 1, 100)]
MASTER = {"exposure_time_absolute": ("auto_exposure", 1), "focus_absolute": ("focus_automatic_continuous", 0),
          "white_balance_temperature": ("white_balance_automatic", 0)}


def make_sysfs(root: Path, cams) -> Path:
    """cams: (port path, serial, N of its first node); each a BRIO behind hub 3-1 or on a root port,
    with nodes N (capture, index 0), N+1 (metadata), N+2 (infrared), N+3 (metadata)."""
    usb, devs, cls = root / "devices" / "platform" / "usb3", root / "bus" / "usb" / "devices", root / "class" / "video4linux"
    for p in (devs, cls):
        p.mkdir(parents=True)

    def device(port, files):
        parent = usb / port.split(".")[0] if "." in port else usb
        d = parent / port
        d.mkdir(parents=True, exist_ok=True)
        for k, v in files.items():
            (d / k).write_text(f"{v}\n")
        (devs / port).symlink_to(d)
        return d
    device("3-1", {"idVendor": "05e3", "idProduct": "0626", "product": "USB3.1 Hub", "speed": "5000", "version": " 3.20"})
    for i, (port, serial, n) in enumerate(cams):
        d = device(port, {"idVendor": "046d", "idProduct": "085e", "product": "Logitech BRIO", "serial": serial,
                          "busnum": port.split("-")[0], "devnum": 2 + i, "speed": "5000", "version": " 3.20"})
        for intf, cls_ in ((":1.0", "0e"), (":1.1", "0e"), (":1.3", "01")):
            (d / f"{port}{intf}").mkdir()
            (d / f"{port}{intf}" / "bInterfaceClass").write_text(f"{cls_}\n")
        for k in range(4):
            node = d / f"{port}:1.0" / "video4linux" / f"video{n + k}"
            node.mkdir(parents=True)
            (node / "index").write_text(f"{k}\n")
            (node / "name").write_text("Logitech BRIO\n")
            (cls / f"video{n + k}").symlink_to(node)
    codec = root / "devices" / "platform" / "rpi-hevc-dec" / "video4linux" / "video19"     # not USB: ignored
    codec.mkdir(parents=True)
    (codec / "index").write_text("0\n")
    (cls / "video19").symlink_to(codec)
    return root


class FakeV4l2Ctl:
    """v4l2-ctl over each capture node's controls, as uvcvideo holds them."""

    def __init__(self, nodes, old_names=False, lacking=()):
        self.old, self.calls = old_names, []
        self.specs = {(o if old_names and o else n): (t, lo, hi, step, default)
                      for n, o, t, lo, hi, step, default in BRIO_CTRLS if n not in lacking}
        self.values = {node: {k: s[4] for k, s in self.specs.items()} for node in nodes}
        self.names = {n: (o if old_names and o else n) for n, o, *_ in BRIO_CTRLS}
        self.recent = {v: k for k, v in self.names.items()}

    def get(self, node, name):
        return self.values[node][self.names.get(name, name)]

    def run(self, cmd, **kw):
        self.calls.append(cmd)
        assert cmd[:2] == ["v4l2-ctl", "-d"] and cmd[2] in self.values, cmd
        node, vals = cmd[2], self.values[cmd[2]]
        if cmd[3:] == ["--list-ctrls"]:
            lines = ["", "User Controls", ""]
            for i, (k, (t, lo, hi, step, default)) in enumerate(self.specs.items()):
                rest = (f"default={default} value={vals[k]}" if t == "bool" else
                        f"min={lo} max={hi} step={step} default={default} value={vals[k]}" if t == "int" else
                        f"min={lo} max={hi} default={default} value={vals[k]} (Mode)")
                ident = "" if self.old else f" 0x{0x00980900 + i:08x}"
                lines.append(f"{k:>31}{ident} ({t}){' ' * (8 - len(t))}: {rest}")
            return subprocess.CompletedProcess(cmd, 0, "\n".join(lines) + "\n", "")
        assert cmd[3] == "-c" and len(cmd) == 5, cmd
        for pair in cmd[4].split(","):
            k, v = pair.split("=")
            if k not in self.specs:
                return subprocess.CompletedProcess(cmd, 1, "", f"unknown control '{k}'\n")
            master = MASTER.get(self.recent[k])
            if master and self.get(node, master[0]) != master[1]:          # set while its auto flag is on
                return subprocess.CompletedProcess(cmd, 255, "", "VIDIOC_S_EXT_CTRLS: failed: Permission denied\n")
            t, lo, hi, step, _ = self.specs[k]
            v = int(v)
            vals[k] = min(hi, lo + (v - lo + step // 2) // step * step) if t == "int" else v
        return subprocess.CompletedProcess(cmd, 0, "", "")

    def sets(self):
        return [c[4] for c in self.calls if c[3] == "-c"]


@pytest.fixture
def rig(tmp_path):
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference*.yaml"))
    (path / "calibration.yaml").write_text("calibrated_at: null\nhistory: []\n")
    return RigConfig.load(path=str(path))


def edit_config(rig, edit) -> RigConfig:
    path = Path(rig.path) / "config.yaml"
    cfg = yaml.safe_load(path.read_text())
    edit(cfg)
    path.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return RigConfig.load(path=rig.path)


def with_serials(rig, a="SA", b="SB", **where) -> RigConfig:
    def edit(cfg):
        cfg["cameras"]["b"]["enabled"] = True
        for c, s in (("a", a), ("b", b)):
            cfg["cameras"][c]["uvc"]["device"].update(serial=s, **({"location": where[c]} if c in where else {}))
    return edit_config(rig, edit)


def test_sysfs_finds_each_brio_by_serial_its_port_and_its_capture_node(tmp_path):
    root = make_sysfs(tmp_path / "sys", [("3-1.2", "SA", 0), ("1-1", "SB", 8)])   # video10 lists before video8
    devs = {d["location"]: d for d in v4l2.usb_devices(root)}
    assert set(devs) == {"3-1", "3-1.2", "1-1"}                       # the hub too; the codec's node is not USB
    a, b = devs["3-1.2"], devs["1-1"]
    assert (a["serial"], a["video_index"], a["node"], b["video_index"], b["node"]) == ("SA", 0, "/dev/video0", 8, "/dev/video8")
    assert {k: a[k] for k in ("vendor", "product", "bus", "devnum", "speed", "bcd_usb", "video")} == {
        **BRIO, "bus": 3, "devnum": 2, "speed": 3, "bcd_usb": 0x320, "video": True}
    assert "video_index" not in devs["3-1"] and not devs["3-1"]["video"] and "address" not in a
    assert ca.describe({**a, "link": "USB 3 (5 Gb/s)"}).endswith("serial SA  location 3-1.2  USB 3 (5 Gb/s)")


def test_controls_in_uvcc_names_and_units_both_kernel_namings(tmp_path):
    root = make_sysfs(tmp_path / "sys", [("3-1.2", "SA", 0)])
    for old in (False, True):
        fake = FakeV4l2Ctl(["/dev/video0"], old_names=old)
        cam = V4l2Controls(**BRIO, serial="SA", run=fake.run, devices=lambda: v4l2.usb_devices(root))
        got = cam.export()
        assert got["auto_exposure_mode"] == 8 and got["absolute_exposure_time"] == 250    # aperture priority = UVC 8
        assert got["auto_focus"] == 1 and got["auto_white_balance_temperature"] == 1 and got["auto_exposure_priority"] == 1
        assert got["absolute_pan_tilt"] == [0, 0] and got["absolute_zoom"] == 100 and got["power_line_frequency"] == 2
        cam.set("auto_exposure_mode", 1)
        cam.set("absolute_exposure_time", 300)
        cam.set("absolute_pan_tilt", [3600, -3600])
        exp, mode = ("exposure_absolute", "exposure_auto") if old else ("exposure_time_absolute", "auto_exposure")
        assert fake.sets()[-3:] == [f"{mode}=1", f"{exp}=300", "pan_absolute=3600,tilt_absolute=-3600"]
        assert cam.export()["auto_exposure_mode"] == 1 and cam.export()["absolute_pan_tilt"] == [3600, -3600]
        assert cam.held({"absolute_focus": 52, "white_balance_temperature": 5004, "gain": 0}) == {
            "absolute_focus": 50, "white_balance_temperature": 5000, "gain": 0}      # rounded to the step, as held


def test_ensure_through_v4l2_auto_flags_first_focus_from_below_and_a_missing_control(tmp_path, rig):
    root = make_sysfs(tmp_path / "sys", [("3-1.2", "SA", 0)])
    fake = FakeV4l2Ctl(["/dev/video0"])
    cam = V4l2Controls(**BRIO, serial="SA", run=fake.run, devices=lambda: v4l2.usb_devices(root))
    cfg = {**rig.cameras["a"]["uvc"], "absolute_focus": 52}            # a focus tuned through uvcc, off the 5 grid
    r = ensure(cam, cfg)
    sets = fake.sets()
    assert sets[:3] == ["focus_automatic_continuous=0", "auto_exposure=1", "exposure_dynamic_framerate=0"]
    assert sets.index("focus_absolute=30") + 1 == sets.index("focus_absolute=50")   # from below, to the held 50
    assert r["after"]["absolute_focus"] == 50 and r["after"]["absolute_exposure_time"] == 300
    assert ensure(cam, cfg, write=False)["set"] == {}                   # it holds: nothing differs any more
    lacking = FakeV4l2Ctl(["/dev/video0"], lacking=("pan_absolute", "tilt_absolute"))
    cam = V4l2Controls(**BRIO, serial="SA", run=lacking.run, devices=lambda: v4l2.usb_devices(root))
    with pytest.raises(CameraSettingsError, match="no V4L2 control pan_absolute / tilt_absolute for uvc absolute_pan_tilt"):
        ensure(cam, cfg)
    gone = V4l2Controls(**BRIO, serial="SX", run=fake.run, devices=lambda: v4l2.usb_devices(root))
    with pytest.raises(CameraSettingsError, match="0 USB cameras match 046d:085e serial SX"):
        gone.export()


class Streams:
    """OpenCV's streams on the fake Pi: index N shows /dev/videoN, its brightness the exposure there."""

    def __init__(self, fake):
        self.fake = fake

    def open(self, index, size):
        fake, node = self.fake, f"/dev/video{index}"

        class Stream:
            opens, _stopped = 1, False

            def still(self, after=None, timeout=10.0):
                return np.full((24, 32, 3), min(240, 0.4 * fake.get(node, "exposure_time_absolute")), np.uint8)

            def close(self):
                self._stopped = True
        s = Stream()
        s.index = index
        return s


def test_the_preflight_on_linux_finds_twins_by_port_and_the_blink_proves_them(tmp_path, rig, monkeypatch):
    """Two BRIOs reporting one serial: --assign-cameras writes their port paths into rig.yaml, the
    preflight resolves each to its capture node by it, sets the controls through v4l2-ctl and the
    blink darkens each one's own stream; OpenCV is handed /dev/videoN's N."""
    root = make_sysfs(tmp_path / "sys", [("3-1.2", "SN00000000", 0), ("1-1", "SN00000000", 8)])
    monkeypatch.setattr(v4l2, "SYSFS", str(root))
    lines = ca.assign(rig, run=lambda *a, **k: pytest.fail("nothing is run on Linux"))
    assert lines[0] == "USB cameras (sysfs; nothing opened):" and "  camera a = 046d:085e serial SN00000000, port 1-1" in lines
    rig = RigConfig.load(path=rig.path)
    assert {c: rig.cameras[c]["uvc"]["device"]["location"] for c in "ab"} == {"a": "1-1", "b": "3-1.2"}
    fake = FakeV4l2Ctl(["/dev/video0", "/dev/video8"])
    cams = RigCameras(rig, open_camera=Streams(fake).open,
                      uvcc=lambda u: V4l2Controls.from_config(u, run=fake.run))    # the default listing, from SYSFS
    r = cams.preflight()
    assert r["indices"] == {"a": 8, "b": 0} and r["identified_by"] == "serial" and "reordered" not in r
    assert r["blink"]["a"]["a"] > 0.8 and r["blink"]["a"]["b"] == 0.0 and r["blink"]["b"]["b"] > 0.8
    assert fake.get("/dev/video8", "exposure_time_absolute") == 300 and fake.get("/dev/video0", "focus_absolute") == 60
    assert set(cams.stills()) == {"a", "b"}


def test_each_capture_is_opened_at_its_node_with_its_configured_frame_rate(tmp_path, rig, monkeypatch):
    root = make_sysfs(tmp_path / "sys", [("3-1.2", "SA", 0), ("1-1", "SB", 8)])
    monkeypatch.setattr(v4l2, "SYSFS", str(root))
    rig = with_serials(rig)
    rig = edit_config(rig, lambda cfg: cfg["cameras"]["b"].update(capture_fps=10))
    opened = []

    def shared(index, size, fps=None):
        opened.append((index, tuple(size), fps))
        return Streams(None).open(index, size)
    monkeypatch.setattr(rc, "_shared", shared)
    assert RigCameras(rig, uvcc=lambda u: None).open() == {"a": 0, "b": 8}
    assert sorted(opened) == [(0, (3840, 2160), 15), (8, (3840, 2160), 10)]


def test_macos_keeps_uvcc_ioreg_and_avfoundation(rig, monkeypatch):
    """The platform picks the path at each call: darwin is uvcc / ioreg / system_profiler as before."""
    cfg = rig.cameras["a"]["uvc"]
    monkeypatch.setattr(sys, "platform", "darwin")
    assert type(controls_from_config(cfg)) is Uvcc
    asked = []
    uvc.usb_devices(lambda cmd, **kw: (asked.append(cmd[0]), subprocess.CompletedProcess(cmd, 0, "", ""))[1])
    avfoundation_devices(lambda cmd, **kw: (asked.append(cmd[0]), subprocess.CompletedProcess(cmd, 0, "{}", ""))[1])
    assert asked == ["ioreg", "system_profiler"]
    dev = {**BRIO, "location": 0x01100000, "video_index": 3}
    assert avfoundation_index(dev, [{"unique_id": "0x1100000046d085e"}]) == 0     # the unique id's place, not N
    assert uvc.as_location("0x01100000") == 0x01100000 and uvc.location_text(0x01100000) == "0x01100000"
    monkeypatch.setattr(sys, "platform", "linux")
    assert type(controls_from_config(cfg)) is V4l2Controls
    assert avfoundation_devices(lambda *a, **k: pytest.fail("no system_profiler on Linux")) == []
    assert avfoundation_index(dev, []) == 3 and uvc.as_location("3-1.2") == "3-1.2"
