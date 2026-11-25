import shutil

import pytest

from visual_calibration.rig_config import RigConfig, get_rig_path


@pytest.fixture
def uncalibrated(tmp_path):
    """A copy of the rig with nothing solved yet (the real one may be calibrated)."""
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference*.yaml", "local.yaml", "calibration.yaml"))
    (path / "calibration.yaml").write_text("calibrated_at: null\nhistory: []\n")
    return RigConfig.load(path=str(path))


@pytest.fixture(autouse=True)
def no_lens_settle(monkeypatch):
    """uvc.ensure waits for a real lens after a change; fakes have none."""
    from visual_calibration import uvc
    monkeypatch.setattr(uvc, "SETTLE_S", 0.0)


@pytest.fixture(autouse=True)
def no_machine_local_yaml(monkeypatch):
    """Tests see the rig as committed, never this machine's local.yaml (its own one stays usable)."""
    from visual_calibration import rig_config
    monkeypatch.setattr(rig_config, "LOCAL_FILE", "local.test.yaml")
