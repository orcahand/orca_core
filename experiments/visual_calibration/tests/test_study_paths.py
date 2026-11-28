"""The hand study's folders: a run's under the rig that measured the hand, else the shared one."""

import os

import pytest

from hand_study import paths
from visual_calibration.rig_config import RigConfig


def test_a_run_is_filed_under_its_rig_and_hand(orca_home, monkeypatch):
    rig = RigConfig.load(rig_id="rig-1")
    run = paths.new_run(rig, "ser-0001", protocol="short")
    assert run.parent == orca_home / "rigs" / "rig-1" / "runs" / "ser-0001"
    assert len(run.name) == len("20261123-201500") and run.name[8] == "-"
    info = paths.run_info(run)
    assert (info["rig"], info["hand"], info["protocol"]) == ("rig-1", "ser-0001", "short")
    monkeypatch.setenv(paths.RUN_ENV, str(run))
    assert paths.study_dir() == run
    monkeypatch.delenv(paths.RUN_ENV)
    assert paths.study_dir() == paths.SHARED == paths.UI_STATE / "visual_calibration" / "hand_study"
    with pytest.raises(ValueError):
        paths.new_run(rig, "../ser-0001")


def test_two_runs_in_one_second_get_their_own_folders(orca_home):
    rig = RigConfig.load(rig_id="rig-1")
    runs = {paths.new_run(rig, "ser-0001") for _ in range(3)}
    assert len(runs) == 3 and all(paths.run_info(r)["hand"] == "ser-0001" for r in runs)


def test_the_tests_never_reach_the_real_home():
    """conftest points HOME and ORCA_HOME into the session's temporary folder before any import."""
    import pwd
    real = pwd.getpwuid(os.getuid()).pw_dir
    for p in (paths.UI_STATE, paths.SHARED, paths.STUDY):
        assert not str(p).startswith(real + os.sep)


def test_the_progress_page_reads_the_console_orca_ui_names(monkeypatch):
    """hand_study.server asked :5001 whatever port the console ran on; it asks hw.UI ($ORCA_UI), as the run does."""
    import io
    import json
    from hand_study import hw, server
    asked = []

    def urlopen(url, timeout=None):
        asked.append(url)
        return io.BytesIO(json.dumps({"state": "connected", "torque_enabled": True}).encode())
    monkeypatch.setattr(hw, "UI", "http://127.0.0.1:5077/api")
    monkeypatch.setattr(server.urllib.request, "urlopen", urlopen)
    out = server.progress()
    assert asked == ["http://127.0.0.1:5077/api/status", "http://127.0.0.1:5077/api/visual-calibration/turntable"]
    assert out["hand"]["state"] == "connected" and out["hand"]["torque"] is True


@pytest.mark.parametrize("named, ui", [("http://127.0.0.1:5077", "http://127.0.0.1:5077/api"),
                                       ("/Users/someone/code/orca_ui", "http://127.0.0.1:5001/api"),
                                       ("", "http://127.0.0.1:5001/api")])
def test_orca_ui_is_the_console_only_when_it_is_a_url(named, ui):
    """orca-ui gives a run its URL in ORCA_UI; setup_rig.sh and the doctor take ORCA_UI as the checkout."""
    import subprocess
    import sys
    from pathlib import Path
    out = subprocess.run([sys.executable, "-c", "from hand_study import hw; print(hw.UI, hw.WS)"],
                         cwd=Path(__file__).resolve().parents[1], env={**os.environ, "ORCA_UI": named},
                         capture_output=True, text=True, check=True).stdout.split()
    assert out == [ui, ui.replace("http", "ws", 1)[:-4] + "/ws"]
