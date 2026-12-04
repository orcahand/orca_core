import shutil
import sys

import pytest
import yaml

from visual_calibration.rig_config import RigConfig, get_rig_path

TEST_BOARD = "TESTRIGBOARD0001"     # the tests' rig board (the tracked turntable.yaml pins none)


@pytest.fixture(autouse=True)
def orca_home(tmp_path, monkeypatch, request):
    """Every test keeps the rig's and the hands' files in its own ORCA_HOME, never the real one, with
    one rig: TEST_BOARD's, its rig.yaml pinning that board (as a rig's own rig.yaml does). A test
    marked `no_rig` starts with no rig folder."""
    home = tmp_path / "orca_home"
    monkeypatch.setenv("ORCA_HOME", str(home))
    if request.node.get_closest_marker("no_rig") is None:
        folder = home / "rigs" / TEST_BOARD
        folder.mkdir(parents=True)
        (folder / "rig.yaml").write_text(yaml.safe_dump({"turntable": {"board": {"usb_serial": TEST_BOARD}}}))
    return home


def pytest_configure(config):
    config.addinivalue_line("markers", "no_rig: the test's ORCA_HOME has no rig folder (see orca_home)")


@pytest.fixture
def macos(monkeypatch):
    """The rig Mac's platform (uvcc, ioreg, AVFoundation), whichever computer runs the tests."""
    monkeypatch.setattr(sys, "platform", "darwin")


@pytest.fixture
def linux(monkeypatch):
    """Linux (sysfs, v4l2-ctl, V4L2), whichever computer runs the tests."""
    monkeypatch.setattr(sys, "platform", "linux")


@pytest.fixture
def uncalibrated(tmp_path):
    """A copy of the rig with nothing solved yet (the real one may be calibrated)."""
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference.yaml"))
    (path / "calibration.yaml").write_text("calibrated_at: null\nhistory: []\n")
    return RigConfig.load(path=str(path))
