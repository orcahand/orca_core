"""A hand measured on the rig: the run plans over the ranges the hand has, from a copy of its model."""
import json
import os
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


def test_preflight_names_the_port_the_hand_answers_on(monkeypatch):
    """One board's two ports are one candidate, so nothing is pinned: the log names the motor port,
    the pin only when orca-ui reports no port (it used to say "on None")."""
    from hand_study import night
    st = {"state": "connected", "model": MODEL, "board_pinned": None,
          "ports": {"motor": "/dev/cu.usbmodem201", "tactile": "/dev/cu.usbmodem203", "encoder": None}}
    assert night.connected_port(st) == "/dev/cu.usbmodem201"
    assert night.connected_port({**st, "ports": {}, "board_pinned": "/dev/cu.usbmodem101"}) == "/dev/cu.usbmodem101"
    assert night.connected_port({"state": "connected"}) is None
    motors = [{"id": i, "hw_error": 0, "temp_c": 30.0} for i in range(17)]
    answers = {"/status": st, "/hand/info": {"hand": {"id": "ser-0001"}}, "/motors/direct": {"motors": motors},
               night.TT_STATE: {"connected": True, "angle": 0.0}}
    monkeypatch.setattr(night, "call", lambda path, *a, **k: answers[path])
    monkeypatch.setattr(night.Night, "study_map_on", staticmethod(lambda: False))
    monkeypatch.setattr(night.Night, "check_rig", lambda self: "rig calibrated")
    n = night.Night.__new__(night.Night)
    n.spec, said = {"hand": "ser-0001"}, []
    n.log = said.append
    n.preflight({"name": "preflight"})
    assert len(said) == 1 and f"ser-0001 connected ({MODEL} on /dev/cu.usbmodem201)" in said[0]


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
    assert (p["steps"][1]["taken"], p["steps"][1]["poses"], p["steps"][1]["label"]) == (2, 4, "training poses")
    assert p["eta_s"] == 4 * 60 // 2 + 2 * 60 and p["state"] == "running"
    assert p["photos"]["b"] == "sessions/t-N07-short/configs/p0/v000_b.jpg" and p["photos"]["a"].startswith("sessions/t-N07-short")
    assert (p["recorded"], p["cut_short"], p["workers"]) == (False, None, [])


def test_the_fit_residual_is_followed_over_the_run_warn_only(monkeypatch):
    """Baseline: the median of the first good poses; now: of the last ones, in the order taken.
    Suspect poses are left out, a blunder (over RMS_MAX_PX) never sets the baseline. While the
    drift limits are off (rig_check.DRIFT_ON) nothing warns."""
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
    monkeypatch.setattr(rig_check, "DRIFT_ON", True)                   # once the owner sets them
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


@pytest.mark.no_rig                                                     # tmp_path holds nothing else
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
    assert RigConfig.load().hand_study == {"mask_only_max": 0.15, "mask_only_max_camera": {"b": 0.20},
                                           "min_views_per_camera": 2, "mask_only": "abort", "plate_speed_deg_s": 30.0,
                                           "plate_settle_s": 0.0, "hand_speed_deg_s": 45.0,
                                           "baseline_max_px": {"right": 6.0, "left": 6.0}}
    assert estimate.suspect(QUALITY) == [{"kind": "mask_only", "view": "10°", "angle": 10.0, "share": 0.16,
                                          "text": "10°: 16% of the mask not hand (rods, cables, the plate, shadow?)"}]
    assert estimate.suspect(QUALITY, 0.2) == []
    on_b = [{**q, "camera": "b"} for q in QUALITY]          # camera B (the hand's cables in view): its own 0.20
    assert estimate.suspect(on_b) == [] and estimate.suspect(on_b, {"*": 0.15}) != []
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
    est = {"mount": [0.0] * 6, "rms_px": 3.36, "quality": QUALITY, "suspect": estimate.suspect(QUALITY)}
    (zero / "est.json").write_text(json.dumps(est))
    n = night.Night.__new__(night.Night)
    n.tag, n.spec, lines = "t", {"steps": []}, []
    n.log = lines.append
    if mode == "abort":
        with pytest.raises(night.MountStop) as stopped:
            n.mount({"from": str(tmp_path / "base")})
        assert stopped.value.record["stopped_by"] == ["mount_suspect"]
        assert any("16% of the mask not hand" in w for w in stopped.value.record["suspect"])
        return
    n.mount({"from": str(tmp_path / "base")})
    assert any(x.startswith("mount check: masks flagged, the run goes on") and "16%" in x for x in lines)
    assert json.loads((tmp_path / "mount_t.json").read_text())["mask_warnings"] == [w["text"] for w in est["suspect"]]
    est["quality"][1]["finger_missed"] = 0.4                      # fingers missed: still the end of the run
    est["suspect"] = estimate.suspect(est["quality"])
    (zero / "est.json").write_text(json.dumps(est))
    with pytest.raises(night.MountStop) as stopped:
        n.mount({"from": str(tmp_path / "base")})
    assert any("misses 40% of the fingers" in w for w in stopped.value.record["suspect"])
    est.update(quality=QUALITY[:1], suspect=estimate.suspect(QUALITY[:1]), rms_px=12.5)     # nor the fit's limit
    (zero / "est.json").write_text(json.dumps(est))
    with pytest.raises(night.MountStop, match=r"wrong way round \(fit 12\.5 px, limit 6 px\)") as stopped:
        n.mount({"from": str(tmp_path / "base")})
    assert stopped.value.record["stopped_by"] == ["rms_gate"]


def test_the_mount_check_goes_by_the_suspect_kinds_not_their_wording(monkeypatch):
    """Review 26 Nov: night told the mask-only views apart by rendering estimate's texts again; the
    solve's suspect entries now say their kind, and an older est.json's texts still read."""
    from hand_study import analysis, estimate, night
    from visual_calibration import rig_config
    monkeypatch.setattr(rig_config.RigConfig, "hand_study", property(lambda self: {"mask_only_max": 0.15, "mask_only": "warn"}))
    quality = [{**QUALITY[0], "angle": 10.0, "camera": "b", "mask_only": 0.26}, {**QUALITY[1], "finger_missed": 0.4}]
    sus = estimate.suspect(quality)
    assert [w["kind"] for w in sus] == ["mask_only", "finger_missed"] and sus[0]["view"] == "10° (camera b)"
    reworded = [{**sus[0], "text": "10° (camera b): mostly not hand"}, sus[1]]   # any wording: the kind decides
    why, warned = night.Night.mount_suspect({"suspect": reworded, "quality": quality})
    assert warned == ["10° (camera b): mostly not hand"] and why == [sus[1]["text"]]
    old = ["10°: 16% of the mask not hand (rods, cables, shadow?)"]                # an older est.json: text only
    assert night.Night.mount_suspect({"suspect": old}) == (old, [])
    assert analysis.suspect_texts(sus + old) == [sus[0]["text"], sus[1]["text"], old[0]]


# ---- the plate through a hand run's photos (hand_study.hw.Turntable, hand_study.collect)

class PlateConsole:
    """orca-ui's turntable endpoints as the rig's turntable.yaml has them (hold_after_move: false):
    a move holds the torque only when it asks to; `miss`: the next move stops this far off."""

    def __init__(self):
        from hand_study import hw
        self.tt, self.calls, self.angle, self.torque, self.miss = hw.TT, [], 0.0, False, 0.0

    def __call__(self, path, body=None, timeout=120.0):
        self.calls.append((path, body))
        if path == self.tt + "/move":
            self.angle, self.torque, self.miss = body["angle"] + self.miss, body.get("hold") is True, 0.0
        elif path == self.tt + "/torque-off":
            self.torque = False
        return {"angle": self.angle, "torque": self.torque, "busy": False}

    def moves(self) -> list[dict]:
        return [b for p, b in self.calls if p == self.tt + "/move"]

    def last(self) -> str:
        return [p for p, _ in self.calls if p != self.tt][-1]


def test_a_hand_run_holds_the_plate_through_each_photo(monkeypatch):
    """Released after a move, the hand's cables pulled the plate up to 15° off its stop before the
    photo (2026-11-26); held, at most 1°. Every step of a move asks for the hold, a retry too."""
    from hand_study import hw
    console = PlateConsole()
    monkeypatch.setattr(hw, "call", console)
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)
    plate = hw.Turntable()
    assert plate.move(40.0)["torque"] and console.angle == 40.0
    assert [m["angle"] for m in console.moves()] == [40.0]                          # one move per leg
    assert all(m["hold"] is True for m in console.moves())
    assert [m.get("approach_up", True) for m in console.moves()] == [True]              # it ends turning up
    console.calls.clear()
    console.miss = 3.0                                                  # a missed stop: torque off, smaller steps
    assert plate.move(50.0, log=lambda *a: None)["torque"]
    assert (console.tt + "/torque-off", {}) in console.calls and all(m["hold"] is True for m in console.moves())
    plate.off()
    assert not console.torque
    console.calls.clear()
    hw.Turntable(hold=False).move(60.0)                                 # turntable.yaml's default: released
    assert not console.torque and all(m["hold"] is False for m in console.moves())


class _Hand:
    target = None

    def __init__(self, stream):
        pass

    def torque(self, on):
        self.target = {} if on else None

    def guard(self):
        pass

    def move(self, q, speed=30.0):
        self.target = dict(q)

    def sample(self):
        return {"temp_c": [34.0]}


@pytest.mark.parametrize("ending", ["done", "error", "ctrl-c"])
def test_the_plate_is_released_however_the_collection_ends(tmp_path, monkeypatch, ending):
    """A hand run's poses (hand_study.collect): the plate holds at each stop through its photos and is
    released at the end, on an error and on a Ctrl-C (run_hand from the command line); a run killed
    outright is left to the console (its hold lease, Stop, E-STOP: orca_ui's tests)."""
    from hand_study import collect, hw
    console = PlateConsole()
    monkeypatch.setattr(hw, "call", console)
    monkeypatch.setattr(collect, "call", console)
    shots = []

    class Camera:
        names = ["a", "b"]

        def shots(self):
            assert console.torque, "a photo of a plate the hand's cables can pull off its stop"
            shots.append(console.angle)
            if ending != "done" and len(shots) == 3:
                raise KeyboardInterrupt() if ending == "ctrl-c" else RuntimeError("a camera went away")
            return {"a": b"jpg", "b": b"jpg"}

        def close(self):
            pass
    monkeypatch.setattr(collect, "Camera", Camera)
    monkeypatch.setattr(collect, "Hand", _Hand)
    monkeypatch.setattr(collect, "Stream", lambda: type("S", (), {"close": lambda self: None})())
    monkeypatch.setattr(collect, "SETTLE_S", 0.0)
    monkeypatch.setattr(collect, "PLATE_SETTLE_S", 0.0)
    session = tmp_path / "S01"
    session.mkdir()
    (session / "plan.json").write_text(json.dumps({"angles": [0.0, 30.0], "calibration": "none",
                                                   "configs": [{"id": "c1", "q": {}}, {"id": "c2", "q": {}}]}))
    if ending == "done":
        collect.run(session, log=lambda *a: None)
        assert shots == [0.0, 30.0, 30.0, 0.0]
    else:
        with pytest.raises(KeyboardInterrupt if ending == "ctrl-c" else RuntimeError):
            collect.run(session, log=lambda *a: None)
    assert all(m["hold"] is True for m in console.moves())
    assert console.last() == console.tt + "/torque-off" and not console.torque


def test_photos_the_plate_moved_through_are_taken_again_once(tmp_path, monkeypatch):
    """The console's hold lease runs out ~20 s after a move: one running out mid-photo lets the
    hand's cables pull the plate off, and the views kept the angle read before them. Moved more than
    MISS_DEG during the photos: back onto the stop and once more; moving again, the steadier set."""
    from hand_study import collect, hw
    console = PlateConsole()
    monkeypatch.setattr(hw, "call", console)
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)
    monkeypatch.setattr(collect, "PLATE_SETTLE_S", 0.0)
    drifts = [4.0, 0.2]

    class Camera:
        def shots(self):
            n = len(drifts)
            console.angle += drifts.pop(0) if drifts else 3.0         # the plate pulled off mid-photo
            return {"a": f"set{n}".encode()}
    plate, said = hw.Turntable(), []
    plate.move(30.0)
    views = collect.photograph_still(Camera(), plate, tmp_path, 30.0, said.append)
    assert [m["angle"] for m in console.moves()] == [30.0, 30.0]                     # one move, back onto the stop once
    assert (tmp_path / "v030.jpg").read_bytes() == b"set1" and views[0]["angle"] == 30.0
    assert "taking them again" in said[0]
    drifts[:] = [5.0, 2.5]                                              # both sets moved: the one that moved less
    plate.move(30.0)
    views = collect.photograph_still(Camera(), plate, tmp_path, 30.0, said.append)
    assert (tmp_path / "v030.jpg").read_bytes() == b"set1" and "keeping the set the plate moved 2.5°" in said[-1]


def test_a_hot_plate_motor_is_waited_for_not_a_failed_run(monkeypatch):
    """orca-ui refuses a held move above 60 °C: the run's plate took that as a failed move, retried
    it in smaller steps (each refused again) and failed the run. It waits like the hand's motors:
    torque off until 55 °C, then the same step; still hot after COOL_WAIT_S, a clear stop."""
    from hand_study import hw
    console = PlateConsole()
    temps = [64.0, 58.0, 55.0]
    hot = [True]

    def call(path, body=None, timeout=120.0):
        if path == console.tt + "/move" and hot[0]:
            hot[0] = False
            raise hw.ApiError(f'{path}: 409 {{"detail":"turntable motor at 64 °C: let it cool"}}')
        out = console(path, body)
        return {**out, "temperature_c": temps.pop(0) if temps and path == console.tt else 40.0}
    monkeypatch.setattr(hw, "call", call)
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)
    said = []
    plate = hw.Turntable()
    assert plate.move(10.0, log=said.append)["torque"] and console.angle == 10.0
    assert [m["angle"] for m in console.moves()] == [10.0]                # the same step, once cool
    assert (console.tt + "/torque-off", {}) in console.calls and not any("retrying" in s for s in said)
    assert "cooled to 55 °C" in said[-1]
    hot[0], clock = True, [0.0]                                         # never cools (40 °C > 30 °C)
    plate.COOL_TO_C = 30.0
    monkeypatch.setattr(hw.time, "time", lambda: clock.__setitem__(0, clock[0] + 60.0) or clock[0])
    with pytest.raises(hw.Abort, match="still at 40.0 °C after 10 min"):
        plate.move(20.0, log=said.append)


def _eta_run(name: str, steps: list, state: dict, workers: int = 3):
    run = paths.new_run(RigConfig.load(), name, protocol="night_quick")
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": steps}))
    (run / "night" / "t.state.json").write_text(json.dumps(state))
    (run / "night" / "workers.json").write_text(json.dumps([{"pid": 1, "alive": True}] * workers))
    return run


def _pose(block, k: int, est: dict | None = None, t: float | None = None):
    d = block / "configs" / f"p{k:02d}"
    d.mkdir(parents=True, exist_ok=True)
    (d / "meta.json").write_text(json.dumps({"t0": 1000.0 + k}))
    if est is not None:
        (d / "est.json").write_text(json.dumps(est))
        if t is not None:
            os.utime(d / "est.json", (t, t))
    return d


def test_the_time_left_waits_for_the_poses_still_to_solve():
    """Every pose taken, 10 of 26 solved (120 s each), 3 workers: 16 x 120 / 3 = 640 s of solving, then
    the ranges and accuracy steps' 3 minutes, counted down only once the solves are done."""
    run = paths.new_run(RigConfig.load(), "ser-0004", protocol="night_quick")
    block = run / "sessions" / "t-N08-V"
    steps = [{"name": "N08-V", "kind": "collect", "session": str(block), "poses": 26, "minutes": 10},
             {"name": "ranges", "kind": "ranges", "minutes": 2},
             {"name": "accuracy", "kind": "accuracy", "minutes": 1}]
    run = _eta_run("ser-0004b", steps, {"state": "running", "step": "ranges", "step_t0": 1, "done": {"N08-V": {}}})
    for k in range(26):
        _pose(block, k, {"solve_s": 120.0} if k < 10 else None, t=2000.0 + k if k < 10 else None)
    assert run_hand.progress(run)["eta_s"] == 640 + 180
    # A pose's time counts all its passes: the last 10 solved in 2 passes of 120 s -> 16 x 240 / 3.
    for k in range(10):
        _pose(block, k, {"solve_s": 120.0, "solves": 2}, t=3000.0 + k)
    assert run_hand.progress(run)["eta_s"] == 1280 + 180
    # A re-solve rewrites est.json: its new time is read (the cache follows the file's mtime).
    for k in range(10):
        _pose(block, k, {"solve_s": 60.0}, t=4000.0 + k)
    assert run_hand.progress(run)["eta_s"] == 320 + 180
    # A failed solve counts as done, whenever it is written again. Everything solved long ago: the
    # running ranges step has used its minutes (it started at t=1), only the accuracy step's is left.
    for k in range(10, 26):
        (block / "configs" / f"p{k:02d}" / "est.json.error").write_text("x")
    assert run_hand.progress(run)["eta_s"] == 60
    # Solved just now: the ranges step's own 2 minutes count from then.
    os.utime(block / "configs" / "p09" / "est.json")
    assert abs(run_hand.progress(run)["eta_s"] - 180) <= 5


def test_poses_skipped_or_never_taken_are_not_waited_for():
    """A block that is done expects the poses it took; one still taking, its plan's less those skipped."""
    run = paths.new_run(RigConfig.load(), "ser-0005", protocol="night_quick")
    block = run / "sessions" / "t-N08-V"
    steps = [{"name": "N08-V", "kind": "collect", "session": str(block), "poses": 26, "minutes": 10},
             {"name": "accuracy", "kind": "accuracy", "minutes": 1}]
    run = _eta_run("ser-0005b", steps, {"state": "running", "step": "accuracy", "step_t0": 1,
                                        "done": {"N08-V": {}}})
    (block / "configs" / "p00").mkdir(parents=True)
    (block / "configs" / "p00" / "skipped.json").write_text(json.dumps({"why": "fault"}))
    (block / "configs" / "p01").mkdir()                    # a dead motor's pose, left for later
    for k in range(2, 26):
        _pose(block, k, {"solve_s": 120.0}, t=2000.0)
    assert run_hand.progress(run)["eta_s"] == 0
    # Still taking (2 poses left at 1 s a pose): the left-for-later pose is expected, the skipped one
    # not: 1 left, the last taken plus its solve (2 + 120 s), then the accuracy step's minute.
    (run / "night" / "t.state.json").write_text(json.dumps({"state": "running", "step": "N08-V", "done": {}}))
    assert run_hand.progress(run)["eta_s"] == 122 + 60
    p = run_hand.solve_left(json.loads((run / "night" / "t.json").read_text()),
                            {"done": {}}, [{"alive": True}] * 1, 6.0)
    assert p[0] == pytest.approx(6.0 + 120.0)              # 1 pose left: the last taken plus its solve
    (block / "configs" / "p00" / "skipped.json").unlink()   # no longer skipped: 2 left
    p = run_hand.solve_left(json.loads((run / "night" / "t.json").read_text()), {"done": {}}, [{"alive": True}] * 1, 6.0)
    assert p[0] == pytest.approx(2 * 120.0)


def test_a_pose_taken_again_is_waited_for():
    """night.retake moves a pose to retakes/<pose>-<k> before photographing it again: it is expected
    until the new look is solved."""
    run = paths.new_run(RigConfig.load(), "ser-0006", protocol="night_quick")
    block = run / "sessions" / "t-C01-check"
    steps = [{"name": "C01-check", "kind": "collect", "session": str(block), "poses": 12, "minutes": 5},
             {"name": "check", "kind": "check", "minutes": 1}]
    run = _eta_run("ser-0006b", steps, {"state": "running", "step": "check", "step_t0": 1, "done": {"C01-check": {}}})
    for k in range(12):
        _pose(block, k, {"solve_s": 90.0}, t=2000.0)
    assert run_hand.progress(run)["eta_s"] == 0        # all solved long ago: the check's minute is used up
    (block / "retakes").mkdir()
    for k, name in ((0, "p00-1"), (1, "p01-recheck")):
        (block / "configs" / f"p{k:02d}").rename(block / "retakes" / name)
    # 2 expected again: the later of one solve (90 s) and 2 x 90 / 3, then the check's minute.
    assert run_hand.progress(run)["eta_s"] == 90 + 60
    # A second recheck's folder names its pose too; a retake whose new look was skipped is not waited for.
    (block / "retakes" / "p01-recheck").rename(block / "retakes" / "p01-recheck-2")
    assert run_hand._RETAKE.fullmatch("p01-recheck-2")["pose"] == "p01"
    (block / "configs" / "p00").mkdir()
    (block / "configs" / "p00" / "skipped.json").write_text(json.dumps({"why": "fault"}))
    (run / "night" / "workers.json").write_text(json.dumps([{"pid": 1, "alive": True}]))
    assert run_hand.progress(run)["eta_s"] == 90 + 60      # one worker: p01 still expected, p00 not (else 180)


def test_the_console_s_time_left_follows_the_block_s_own_pace(tmp_path):
    metas = []
    for k in range(6):
        d = tmp_path / f"c{k}"
        d.mkdir()
        (d / "meta.json").write_text(json.dumps({"t0": 1000.0 + 20.0 * k}))
        metas.append(d / "meta.json")
    assert run_hand.pace(metas) == pytest.approx(20.0)
    assert run_hand.pace(metas[:4]) is None


def test_the_time_left_is_not_stretched_by_a_cooling_pause():
    """progress() of a running block: a 600 s cooling pause in 12 poses leaves the pace at 22 s a pose."""
    run = paths.new_run(RigConfig.load(), "ser-0003", protocol="night_quick")
    block = run / "sessions" / "t-N08-V"
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": [
        {"name": "N08-V", "kind": "collect", "session": str(block), "poses": 26, "minutes": 60}]}))
    (run / "night" / "t.state.json").write_text(json.dumps({"state": "running", "step": "N08-V", "done": {}}))
    t = 1000.0
    for k in range(12):
        (block / "configs" / f"p{k:02d}").mkdir(parents=True)
        (block / "configs" / f"p{k:02d}" / "meta.json").write_text(json.dumps({"t0": t}))
        t += 22.0 + (600.0 if k == 5 else 0.0)
    p = run_hand.progress(run)
    assert p["steps"][0]["taken"] == 12 and p["eta_s"] == round(22.0 * (26 - 12))


def test_the_motor_family_is_the_hands_not_a_dynamixel_default(tmp_path, monkeypatch):
    """Review 4 Dec: the console starts a run with no --motors, so every hand ran as Dynamixel (a fault: a reboot),
    Feetech ones too. Now its config's motor_type, else the family orca-ui found when this hand connected."""
    from hand_study import hw
    cfg = tmp_path / "config.yaml"
    cfg.write_text("type: right\n")
    info = {"hand": {"id": "ser-0001"}, "guided_tension_defaults": {"motor_type": "feetech"}}
    monkeypatch.setattr(hw, "call", lambda path, *a, **k: info if path == "/hand/info" else pytest.fail(path))
    assert run_hand.motor_family("ser-0001", cfg) == "feetech"
    assert run_hand.motor_family("ser-0002", cfg) == "dynamixel", "another hand connected: not this one's family"
    assert run_hand.motor_family("ser-0001", cfg, ask=False) == "dynamixel"
    cfg.write_text("type: right\nmotor_type: dynamixel\n")
    assert run_hand.motor_family("ser-0001", cfg) == "dynamixel", "pinned in its config"

    def down(path, *a, **k):
        raise OSError("no console")
    monkeypatch.setattr(hw, "call", down)
    cfg.write_text("type: right\n")
    assert run_hand.motor_family("ser-0001", cfg) == "dynamixel"
    assert run_hand.parser().parse_args([]).motors is None
    assert run_hand.parser().parse_args(["--motors", "feetech"]).motors == "feetech"
