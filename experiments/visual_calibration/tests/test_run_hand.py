"""A hand measured on the rig: the run plans over the ranges the hand has, from a copy of its model."""
import json
from pathlib import Path

import pytest
import yaml
from orca_core import hand_store, load_config

from hand_study import paths, run_hand
from visual_calibration.rig_config import RigConfig

MODEL = "orcahand-right"


def test_the_run_plans_over_the_ranges_the_hand_has(tmp_path):
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0001", "model": MODEL}))
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-10.0, 90.0]}}))
    hand, model, roms = run_hand.the_hand("ser-0001")
    assert (hand, model, roms["index_mcp"]) == ("ser-0001", MODEL, [-10.0, 90.0])
    cfg = yaml.safe_load(run_hand.run_config(tmp_path, model, roms).read_text())
    packaged = load_config(model_name=MODEL)["joint_roms"]
    assert cfg["joint_roms"]["index_mcp"] == [-10.0, 90.0] and packaged["index_mcp"] != [-10.0, 90.0]
    assert cfg["joint_roms"]["wrist"] == packaged["wrist"] and cfg["joint_to_motor_map"]
    with pytest.raises(SystemExit, match="connect it once"):
        run_hand.the_hand("ser-0002")


def test_a_hand_whose_board_holds_its_ranges_is_planned_over_them():
    from orca_core import board_store
    from orca_core.board_store import BoardIdentity
    folder = hand_store.hand_dir("ser-0001")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0001", "model": MODEL}))
    (folder / hand_store.BOARD_STORE_FILE).write_bytes(board_store.pack(
        {"motor_limits": {1: [0.0, 1.0]}}, identity=BoardIdentity(side="right", serial="ser-0001"),
        joint_ranges={"joint_roms": {"index_mcp": [-12.5, 91.25]}}))
    assert run_hand.the_hand("ser-0001")[2]["index_mcp"] == [-12.5, 91.25]


def test_preflight_needs_the_rig_calibration_orca_ui_uses(monkeypatch):
    from hand_study import night
    from visual_calibration.rig_config import RigConfig
    rig = RigConfig.load(rig_id="rig-1")
    from hand_study import paths
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"rig": "rig-1"})
    ui = {}
    monkeypatch.setattr(night, "call", lambda path, *a, **k: ui)
    n = night.Night.__new__(night.Night)
    with pytest.raises(night.Abort, match="no rig calibration"):
        n.check_rig()
    rig.save_calibration({"calibrated_at": "2026-11-20T10:00:00+00:00"})
    ui.update(calibration_path=rig.calibration_path, calibrated_at="2026-11-19T10:00:00+00:00")
    with pytest.raises(night.Abort, match="restart orca-ui"):
        n.check_rig()
    ui["calibrated_at"] = "2026-11-20T10:00:00+00:00"
    assert n.check_rig() == "rig calibrated 2026-11-20T10:00:00+00:00"


def test_the_run_reaches_every_process_of_it(tmp_path, orca_home):
    """The workers and the fit, started with the run's environment, work in the run's folder."""
    import subprocess
    import sys
    run = tmp_path / "run"
    cfg = run_hand.run_config(run, MODEL, {})
    env = run_hand.run_env(run, cfg)
    assert env["ORCA_HOME"] == str(orca_home) and env["STUDY_ROM_CONFIG"] == str(cfg)
    out = subprocess.run([sys.executable, "-c", "from hand_study import worker, hardstops, paths; "
                          "print(worker.STUDY, hardstops.OUT, paths.SHARED, sep='\\n')"],
                         cwd=run_hand.HERE, env=env, capture_output=True, text=True, check=True).stdout.split("\n")
    assert out[:2] == [str(run), str(run / "proposed")] and out[2].startswith(str(orca_home))


def test_a_console_follows_the_run_from_its_files():
    """Steps done, running and to do, the block's poses, the time left and each camera's newest photo."""
    run = paths.new_run(RigConfig.load(), "ser-0001", protocol="night_quick")
    assert run_hand.latest_run("ser-0001") == run and run_hand.latest_run("ser-0001", with_results=True) is None
    assert run_hand.progress(run)["state"] == "starting"
    short = run / "sessions" / "t-N07-short"
    steps = [{"name": "preflight", "kind": "preflight", "minutes": 1},
             {"name": "N07-short", "kind": "collect", "session": str(short), "poses": 4, "minutes": 4},
             {"name": "N08-V", "kind": "collect", "session": str(run / "sessions" / "t-N08-V"), "poses": 2, "minutes": 2}]
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": steps}))
    (run / "night" / "t.state.json").write_text(json.dumps(
        {"state": "running", "step": "N07-short", "step_t0": 0, "done": {"preflight": {}}}))
    for k, files in enumerate([["v000.jpg", "v000_b.jpg"], ["v090.jpg"]]):
        d = short / "configs" / f"p{k}"
        d.mkdir(parents=True)
        (d / "meta.json").write_text("{}")
        for f in files:
            (d / f).write_bytes(b"jpg")
    p = run_hand.progress(run)
    assert [(s["name"], s["state"]) for s in p["steps"]] == [("preflight", "done"), ("N07-short", "running"), ("N08-V", "todo")]
    assert (p["steps"][1]["taken"], p["steps"][1]["poses"], p["steps"][1]["label"]) == (2, 4, "short block")
    assert p["eta_s"] == 4 * 60 // 2 + 2 * 60 and p["state"] == "running"
    assert p["photos"]["b"] == "sessions/t-N07-short/configs/p0/v000_b.jpg" and p["photos"]["a"].startswith("sessions/t-N07-short")
    assert (p["recorded"], p["cut_short"], p["workers"]) == (False, None, [])


def test_the_fit_residual_is_followed_over_the_run_warn_only(monkeypatch):
    """Baseline: the median of the first good poses; now: of the last ones, in the order taken.
    Suspect poses are left out, a blunder (over RMS_MAX_PX) never sets the baseline. While the
    thresholds are off nothing warns."""
    from hand_study import hardstops
    from visual_calibration import rig_check
    monkeypatch.setattr(rig_check, "DRIFT_POSES", 3)
    run = paths.new_run(RigConfig.load(), "ser-0002", protocol="night_quick")
    blocks = [run / "sessions" / "t-N07-short", run / "sessions" / "t-N08-V"]
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": [
        {"name": "N07-short", "kind": "collect", "session": str(blocks[0]), "poses": 6, "minutes": 4},
        {"name": "N08-V", "kind": "collect", "session": str(blocks[1]), "poses": 3, "minutes": 2}]}))
    (run / "night" / "t.state.json").write_text(json.dumps({"state": "running", "step": "N07-short", "done": {}}))
    assert run_hand.progress(run)["drift"] is None                     # nothing solved yet

    def pose(block, name, t0, rms, suspect=None):
        d = block / "configs" / name
        d.mkdir(parents=True)
        (d / "meta.json").write_text(json.dumps({"t0": t0}))
        if rms is not None:
            (d / "est.json").write_text(json.dumps({"rms_px": rms, **({"suspect": suspect} if suspect else {})}))
    # Taken in this order (t0), named against it: the order is the time's, not the folder's.
    for t0, rms in enumerate([8.0, hardstops.RMS_MAX_PX + 5, 8.4, 8.2]):
        pose(blocks[0], f"p{9 - t0}", t0, rms)
    pose(blocks[0], "p0", 4, 30.0, suspect=["only 2 views show the whole hand"])
    pose(blocks[0], "p1", 5, None)                                     # taken, not solved yet
    d = run_hand.progress(run)["drift"]
    assert d == {"poses": 4, "window": 3, "baseline_px": 8.2, "current_px": 8.4, "ratio": 1.02, "warning": None,
                 "fits": [8.0, hardstops.RMS_MAX_PX + 5, 8.4, 8.2, None]}, "the fit line: every solved pose, a suspect one null"
    for t0, rms in ((6, 12.0), (7, 13.0), (8, 12.5)):
        pose(blocks[1], f"v{t0}", t0, rms)
    d = run_hand.drift(run)
    assert (d["baseline_px"], d["current_px"], d["ratio"], d["warning"]) == (8.2, 12.5, 1.52, None)
    monkeypatch.setattr(rig_check, "THRESHOLDS_ON", True)              # once the owner sets them
    assert "8.2 px to 12.5 px" in run_hand.drift(run)["warning"]
    reads = []
    real = run_hand.read_json
    monkeypatch.setattr(run_hand, "read_json", lambda p: reads.append(Path(p).name) or real(p))
    run_hand.drift(run)
    assert reads == ["t.json", "t.state.json", "est.json"]           # only the pose still unsolved (p1)


def test_a_run_ends_itself_when_the_console_is_gone(tmp_path):
    """orca-ui quit or crashed without killing its run: the run's process group ends on its own."""
    import os
    import subprocess
    import sys
    import time
    pids = tmp_path / "pids"
    child = ("import os, subprocess, sys, time; from hand_study import run_hand; run_hand.watch_console(); "
             "p = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)']); "
             f"open({str(pids)!r}, 'w').write(f'{{os.getpid()}} {{p.pid}}'); time.sleep(60)")
    console = ("import os, subprocess, sys, time; "
               f"subprocess.Popen([sys.executable, '-c', {child!r}], start_new_session=True, "
               f"env={{**os.environ, {paths.CONSOLE_ENV!r}: str(os.getpid())}}); time.sleep(60)")
    proc = subprocess.Popen([sys.executable, "-c", console], cwd=run_hand.HERE)
    deadline = time.time() + 20
    while not (pids.exists() and pids.read_text()) and time.time() < deadline:
        time.sleep(0.1)
    run, worker = map(int, pids.read_text().split())
    proc.kill()
    proc.wait()

    def gone(pid):
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return True
        return False
    deadline = time.time() + 10
    while not (gone(run) and gone(worker)) and time.time() < deadline:
        time.sleep(0.1)
    assert gone(run) and gone(worker)


def test_a_segmenter_that_does_not_load_stops_the_run_before_anything_moves(monkeypatch):
    import os
    with pytest.raises(SystemExit, match="segmenter nope does not load"):
        run_hand.check_segmenter({**os.environ, "STUDY_SEGMENTER": "nope", "PYTHONPATH": str(run_hand.HERE)})


def test_a_lost_turn_in_a_console_run_stops_it_for_a_recalibration(monkeypatch):
    """The console refuses every operation while its run measures: no recalibration from inside the run."""
    from hand_study import night
    monkeypatch.setenv(paths.CONSOLE_ENV, "1")
    n = night.Night.__new__(night.Night)
    with pytest.raises(night.Abort, match="recalibrate the hand, then Measure again"):
        n.rewrap({"name": "N07-short"})


def test_the_workers_solve_on_the_run_s_rig(orca_home, monkeypatch):
    """Two rigs on this computer: a worker of a run on rig-2 fits with rig-2's calibration."""
    from hand_study import estimate
    other = RigConfig.load(rig_id="rig-1")
    rig = RigConfig.load(rig_id="rig-2")
    rig.save_calibration({"calibrated_at": "2026-11-22T10:00:00+00:00"})
    run = paths.new_run(rig, "ser-0001")
    monkeypatch.setattr(paths, "STUDY", run)
    assert paths.run_rig_id() == "rig-2" and estimate.rig_at("").home == rig.home != other.home
    assert estimate.rig_at("").load_calibration()["calibrated_at"] == "2026-11-22T10:00:00+00:00"
    monkeypatch.setattr(paths, "STUDY", orca_home / "no-run")
    monkeypatch.setenv(paths.RIG_ENV, "rig-1")
    assert estimate.rig_at("").home == other.home


def test_a_dead_worker_ends_the_night_and_files_are_read_whole(tmp_path, monkeypatch):
    from hand_study import night
    monkeypatch.setattr(night, "NIGHT", tmp_path)
    night.Night.check_workers()                                         # no workers.json yet
    (tmp_path / "workers.json").write_text('[{"pid": 1, "log": "w0.log", "alive": tr')   # being written
    assert paths.read_json(tmp_path / "workers.json") == {}
    night.Night.check_workers()
    paths.write_json(tmp_path / "workers.json", [{"pid": 1, "log": "w0.log", "alive": True, "returncode": None},
                                                 {"pid": 2, "log": "w1.log", "alive": False, "returncode": -15}])
    night.Night.check_workers()                                         # stopped by run_hand: not dead
    paths.write_json(tmp_path / "workers.json", [{"pid": 1, "log": "w0.log", "alive": False, "returncode": 1}])
    with pytest.raises(night.Abort, match="a solve worker died: see w0.log"):
        night.Night.check_workers()
    assert [p.name for p in tmp_path.iterdir()] == ["workers.json"]     # no temp file left


def test_a_resumed_night_is_no_longer_cut_short(tmp_path, monkeypatch):
    from hand_study import night
    monkeypatch.setattr(night, "NIGHT", tmp_path)
    (tmp_path / "t.json").write_text(json.dumps({"steps": [], "bench": str(tmp_path)}))
    (tmp_path / "t.state.json").write_text(json.dumps({"state": "done", "done": {}, "started": 0, "cut_short": "N08-V"}))
    assert "cut_short" not in night.Night("t", 1.0).state


QUALITY = [{"angle": 10.0, "mask_only": 0.16, "model_only": 0.05, "finger_missed": 0.02},     # 26 Nov: aborted a fine fit
           {"angle": 40.0, "mask_only": 0.04, "model_only": 0.05, "finger_missed": 0.02}]


def test_the_mask_check_comes_from_the_rig_config(tmp_path):
    from hand_study import estimate
    from visual_calibration.rig_config import RigConfigError
    assert RigConfig.load().hand_study == {"mask_only_max": 0.15, "mask_only": "abort"}     # today's behaviour
    assert estimate.suspect(QUALITY) == [{"kind": "mask_only", "view": "10°", "share": 0.16,
                                          "text": "10°: 16% of the mask not hand (rods, cables, shadow?)"}]
    assert estimate.suspect(QUALITY, 0.2) == []
    import shutil
    from visual_calibration.rig_config import get_rig_path
    path = tmp_path / "rig"
    shutil.copytree(get_rig_path(), path)
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    cfg["hand_study"]["mask_only"] = "ignore"
    (path / "config.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(RigConfigError, match="hand_study.mask_only 'ignore'"):
        RigConfig.load(path=str(path))


@pytest.mark.parametrize("mode", ["abort", "warn"])
def test_a_baseline_view_mostly_not_hand_aborts_or_warns(tmp_path, monkeypatch, mode):
    from hand_study import estimate, night
    from visual_calibration import rig_config
    monkeypatch.setattr(rig_config.RigConfig, "hand_study", property(lambda self: {"mask_only_max": 0.15, "mask_only": mode}))
    monkeypatch.setattr(night, "STUDY", tmp_path)
    monkeypatch.setattr(estimate, "FULL_ONLY", False)
    zero = tmp_path / "base" / "configs" / "zero"
    zero.mkdir(parents=True)
    est = {"mount": [0.0] * 6, "rms_px": 6.35, "quality": QUALITY, "suspect": estimate.suspect(QUALITY)}
    (zero / "est.json").write_text(json.dumps(est))
    n = night.Night.__new__(night.Night)
    n.tag, n.spec, lines = "t", {"steps": []}, []
    n.log = lines.append
    if mode == "abort":
        with pytest.raises(night.Abort, match="16% of the mask not hand"):
            n.mount({"from": str(tmp_path / "base")})
        return
    n.mount({"from": str(tmp_path / "base")})
    assert any(x.startswith("mount check: masks flagged, the run goes on") and "16%" in x for x in lines)
    assert json.loads((tmp_path / "mount_t.json").read_text())["mask_warnings"] == [w["text"] for w in est["suspect"]]
    est["quality"][1]["finger_missed"] = 0.4                      # fingers missed: still the end of the run
    est["suspect"] = estimate.suspect(est["quality"])
    (zero / "est.json").write_text(json.dumps(est))
    with pytest.raises(night.Abort, match="misses 40% of the fingers"):
        n.mount({"from": str(tmp_path / "base")})
    est.update(quality=QUALITY[:1], suspect=estimate.suspect(QUALITY[:1]), rms_px=12.5)     # nor the fit's limit
    (zero / "est.json").write_text(json.dumps(est))
    with pytest.raises(night.Abort, match="rms 12.5"):
        n.mount({"from": str(tmp_path / "base")})


def test_the_mount_check_goes_by_the_suspect_kinds_not_their_wording(monkeypatch):
    """Review 26 Nov: night told the mask-only views apart by rendering estimate's texts again; the
    solve's suspect entries now say their kind, and an older est.json's texts still read."""
    from hand_study import analysis, estimate, night
    from visual_calibration import rig_config
    monkeypatch.setattr(rig_config.RigConfig, "hand_study", property(lambda self: {"mask_only_max": 0.15, "mask_only": "warn"}))
    quality = [{**QUALITY[0], "angle": 10.0, "camera": "b"}, {**QUALITY[1], "finger_missed": 0.4}]
    sus = estimate.suspect(quality)
    assert [w["kind"] for w in sus] == ["mask_only", "finger_missed"] and sus[0]["view"] == "10° (camera b)"
    reworded = [{**sus[0], "text": "10° (camera b): mostly not hand"}, sus[1]]   # any wording: the kind decides
    why, warned = night.Night.mount_suspect({"suspect": reworded, "quality": quality})
    assert warned == ["10° (camera b): mostly not hand"] and why == [sus[1]["text"]]
    old = ["10°: 16% of the mask not hand (rods, cables, shadow?)"]                # an older est.json: text only
    assert night.Night.mount_suspect({"suspect": old}) == (old, [])
    assert analysis.suspect_texts(sus + old) == [sus[0]["text"], sus[1]["text"], old[0]]
