"""Per-side hand mounts: a left hand is fitted with its own URDF on its own CAD mount
(reference.hand_mount.left), a right hand exactly as before."""
from pathlib import Path

import numpy as np
import pytest
from orca_core.kinematics.transforms import Transform

from visual_calibration.hand_model import HandModel, description_root
from visual_calibration.overlay import camera_model, hand_in_plate, hand_mount, hand_side, overlay, plate_in_rig

needs_model = pytest.mark.skipif(description_root() is None, reason="orcahand_description checkout not found")

RIGHT = {"translation": [10.37, 0.57, 57.95], "rotation": [90.0, 0.0, 0.0]}    # the mount before sides
CAL_28NOV = {"tower": {"yaw": 179.743, "yaw_from_mounting": -0.257}, "mounting": {"yaw": 180.0}}


def _with(rig, monkeypatch, cal=None, mount=None):
    monkeypatch.setattr(type(rig), "load_calibration", lambda self: cal or {})
    if mount is not None:
        monkeypatch.setitem(rig.raw["reference"], "hand_mount", mount)
    return rig


def _before(rig, m: dict = RIGHT) -> np.ndarray:
    """hand_in_plate as it was before sides (its code at 641841a): Rz(connector yaw) @ the flat hand_mount."""
    from visual_calibration.overlay import connector_yaw, seats
    from visual_calibration.rig_calibration import _rz
    yaw = connector_yaw(rig.load_calibration(), seats(rig))
    return (Transform.from_rotation_translation(_rz(np.array([yaw]))[0], np.zeros(3)) @
            Transform.from_xyz_rpy(m.get("translation", [0, 0, 0]), np.deg2rad(m.get("rotation", [0, 0, 0])))).matrix


@pytest.mark.parametrize("model, side", [("orcahand-left", "left"), ("orcahand-right", "right"),
                                         ("orcahand-touch-left", "left"), ("orcahand-full-left", "left"),
                                         ("orcahand-joint-right", "right"), ("left", "left"), ("Right", "right"),
                                         (None, "right"), ("", "right")])
def test_the_side_comes_from_the_model_name(model, side):
    assert hand_side(model) == side


def test_a_right_hand_is_where_it_always_was(uncalibrated, monkeypatch):
    """Bit for bit the pose of before (the flat mount, the same values), uncalibrated and on the
    28 Nov calibration (tower seated 180°); the default side is the right."""
    assert hand_mount(uncalibrated, "right") == RIGHT
    for cal in (None, CAL_28NOV):
        rig = _with(uncalibrated, monkeypatch, cal)
        assert np.array_equal(hand_in_plate(rig).matrix, _before(rig))
        assert np.array_equal(hand_in_plate(rig, "right").matrix, _before(rig))
        assert overlay(rig, 180.0)["plate_from_hand"] == overlay(rig, 180.0, side="right")["plate_from_hand"]


def test_the_old_flat_form_is_the_right_hand(uncalibrated, monkeypatch):
    rig = _with(uncalibrated, monkeypatch, CAL_28NOV, mount=dict(RIGHT))
    assert hand_mount(rig) == RIGHT
    assert np.array_equal(hand_in_plate(rig, "right").matrix, _before(rig))
    with pytest.raises(ValueError, match="right hand's only"):
        hand_in_plate(rig, "left")


def test_a_left_hand_has_its_own_mount(uncalibrated, monkeypatch):
    rig = _with(uncalibrated, monkeypatch, CAL_28NOV)
    left = hand_mount(rig, "left")
    assert left != hand_mount(rig, "right")
    assert np.array_equal(hand_in_plate(rig, "left").matrix, _before(rig, left))
    assert np.allclose(overlay(rig, 180.0, side="left")["plate_from_hand"], hand_in_plate(rig, "left").matrix, atol=1e-6)
    with pytest.raises(ValueError, match="hand side"):
        hand_in_plate(rig, "middle")
    rig = _with(uncalibrated, monkeypatch, mount={"right": RIGHT})
    with pytest.raises(ValueError, match="no left hand mount"):
        hand_in_plate(rig, "left")


@needs_model
def test_both_hands_stand_on_the_same_rods_and_the_left_is_the_mirror(uncalibrated, monkeypatch):
    """The forearm (one part for both sides, Base_Left/Right.step) sits on the rods the same way: its
    M4 rod channels (right base x -27 / +7 mm, z 0; the left URDF mirrors x) and the tower land on
    the same plate points. The rest is the right hand mirrored through the tower's plane: a left
    hand's little finger where a right hand's thumb is (toward camera A at the 180° park), the palm
    the same way."""
    rig = _with(uncalibrated, monkeypatch)
    R, L = HandModel.load("right"), HandModel.load("left")
    q = {j: 0.0 for j in R.movable}
    pr, pl = R.link_poses(q), L.link_poses(q)
    hr, hl = hand_in_plate(rig, "right"), hand_in_plate(rig, "left")

    def at(hand, pose, p=(0.0, 0.0, 0.0)):
        return hand.apply_to_points((pose.apply_to_points(np.array([p])) * 1000.0))[0]

    I = Transform.identity()
    for y in (-58.0, 0.0):
        rods_r = sorted(at(hr, I, (x / 1000, y / 1000, 0.0))[0] for x in (-27.0, 7.0))
        rods_l = sorted(at(hl, I, (x / 1000, y / 1000, 0.0))[0] for x in (27.0, -7.0))
        assert np.allclose(rods_r, rods_l, atol=1e-9)
    assert np.allclose(at(hr, pr["tower"]), at(hl, pl["tower"]), atol=1e-9)
    # mirrored through the plate plane x = tower x: little finger <-> thumb side, palm (z) the same
    x0 = at(hr, pr["tower"])[0]
    for link in ("thumb_dp", "index_dp", "pinky_dp", "carpals"):
        r, l = at(hr, pr[link]), at(hl, pl[link])
        assert np.allclose([2 * x0 - r[0], r[1], r[2]], l, atol=1e-6)
    eye = plate_in_rig(rig, 180.0).inverse().apply_to_points(camera_model(rig, "a")[1].translation[None])[0]
    toward_a = lambda hand, pose: float(at(hand, pose)[:2] @ eye[:2])          # camera A at the 180° park
    assert toward_a(hr, pr["thumb_dp"]) > toward_a(hr, pr["pinky_dp"])
    assert toward_a(hl, pl["pinky_dp"]) > toward_a(hl, pl["thumb_dp"])
    # orca_ui's mount figures (MountFigures.tsx): seen from above with camera A up, camera B on the
    # left; either hand's thumb on the right, away from camera B, ~100 mm off the hand's line to A
    park = plate_in_rig(rig, 180.0)
    a, b = camera_model(rig, "a")[1].translation, camera_model(rig, "b")[1].translation
    for hand, pose in ((hr, pr), (hl, pl)):
        base = (park @ hand).translation
        to_a = (a - base)[:2] / np.linalg.norm((a - base)[:2])
        left_of_a = np.array([-to_a[1], to_a[0]])
        assert (b - base)[:2] @ left_of_a > 0
        thumb = park.apply_to_points(at(hand, pose["thumb_dp"])[None])[0]
        assert (thumb - base)[:2] @ left_of_a < -50


@needs_model
def test_the_fit_takes_the_mount_of_its_models_side(uncalibrated, monkeypatch):
    from visual_calibration.live_fit import LiveHandFit
    rig = _with(uncalibrated, monkeypatch, CAL_28NOV)
    for side in ("left", "right"):
        f = LiveHandFit(rig, side=side, spacing=6.0)
        assert f.model.side == side and np.array_equal(f.base.matrix, hand_in_plate(rig, side).matrix)


@needs_model
def test_a_run_fits_the_side_its_run_yaml_names(uncalibrated, monkeypatch, tmp_path):
    from hand_study import estimate, paths
    for model, side in (({"model": "orcahand-left"}), "left"), (({"model": "orcahand-right"}), "right"), ({}, "right"):
        monkeypatch.setattr(paths, "run_info", lambda study=None, m=model: dict(m))
        assert estimate.run_side() == side
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"model": "orcahand-mock"})    # no side in the name
    cfg = tmp_path / "config.yaml"
    cfg.write_text("type: left\n")
    monkeypatch.setenv("STUDY_ROM_CONFIG", str(cfg))
    assert estimate.run_side() == "left"                                                    # the run's hand config
    monkeypatch.delenv("STUDY_ROM_CONFIG")
    assert estimate.run_side() == "right"
    monkeypatch.setattr(estimate, "rig_at", lambda at="": _with(uncalibrated, monkeypatch, CAL_28NOV))
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"model": "orcahand-left"})
    f = estimate.StudyFit(spacing=6.0)
    assert f.model.side == "left" and np.array_equal(f.base.matrix, hand_in_plate(f.rig, "left").matrix)
    assert estimate.StudyFit(spacing=6.0, side="right").model.side == "right"


# ---- a left hand mounted the wrong way round, and what a run records of its side

def _baseline(tmp_path, monkeypatch, run: dict, rms: float, steps: list | None = None):
    """Night.mount on a baseline solved at `rms` px, for a run whose run.yaml is `run`."""
    import json
    from hand_study import estimate, night, paths
    monkeypatch.setattr(paths, "run_info", lambda study=None: dict(run))
    monkeypatch.setattr(night, "STUDY", tmp_path)
    monkeypatch.setattr(estimate, "FULL_ONLY", False)
    zero = tmp_path / "base" / "configs" / "zero"
    zero.mkdir(parents=True, exist_ok=True)
    if rms is not None:                         # None: the test wrote its own est.json
        (zero / "est.json").write_text(json.dumps({"mount": [0.0] * 6, "rms_px": rms, "quality": [], "suspect": []}))
    n = night.Night.__new__(night.Night)
    n.tag, n.spec, n.log = "t", {"steps": steps or []}, lambda *a: None
    n.mount({"from": str(tmp_path / "base")})
    return json.loads((tmp_path / "mount_t.json").read_text())


# Skin-model re-solves of the baselines on file (config.yaml hand_study.baseline_max_px, 2 Dec): the
# lowest wrong mount of each kind, both sides.
WRONG = [("left", 9.97), ("left", 8.91), ("left", 10.37), ("right", 9.49)]   # turned, right mount, right URDF; turned


@pytest.mark.parametrize("side, rms", WRONG)
def test_a_hand_mounted_wrong_stops_its_run(side, rms, tmp_path, monkeypatch):
    """Every wrong mount re-solved on the skin pipeline (8.91-11.37 px) passed the old 12 px gate, and
    3 of 15 passed the mask check too; the 6 px limit stops each of them, saying how the hand goes on
    (no repr), and mount_<tag>.json says the rms gate stopped it."""
    import json
    from hand_study import night
    with pytest.raises(night.MountStop) as stopped:
        _baseline(tmp_path, monkeypatch, {"model": f"orcahand-{side}", "side": side}, rms)
    assert isinstance(stopped.value, night.Abort)            # never retried, a resilient night included
    assert str(stopped.value) == (
        f"The hand looks mounted the wrong way round (fit {rms:.1f} px, limit 6 px). Turn it 180° on the plate "
        "and press Start again. If it already faces the right way, tell Diego.")
    record = json.loads((tmp_path / "mount_t.json").read_text())
    assert (record["passed"], record["stopped_by"], record["rms_px"], record["baseline_max_px"], record["side"],
            record["run_kind"]) == (False, ["rms_gate"], rms, 6.0, side, "measurement")
    assert stopped.value.record == record and "suspect" not in record


def test_masks_that_do_not_match_stop_the_run_under_the_limit_and_say_so(tmp_path, monkeypatch):
    import json
    from hand_study import night
    zero = tmp_path / "base" / "configs" / "zero"
    zero.mkdir(parents=True)
    suspect = [{"kind": "mask_missing", "text": "camera A: the mask misses the thumb"}]
    (zero / "est.json").write_text(json.dumps({"mount": [0.0] * 6, "rms_px": 2.4, "quality": [], "suspect": suspect}))
    with pytest.raises(night.MountStop) as stopped:
        _baseline(tmp_path, monkeypatch, {"model": "orcahand-right", "side": "right"}, None)
    record = json.loads((tmp_path / "mount_t.json").read_text())
    assert (record["passed"], record["stopped_by"], record["suspect"]) == (
        False, ["mount_suspect"], ["camera A: the mask misses the thumb"])
    assert str(stopped.value) == (
        "The masks did not match the hand although the fit looks right (fit 2.4 px, limit 6 px): don't turn the "
        "hand. Check the light and the background, then press Start again; if it stops again, tell Diego.")
    assert "Turn it 180°" not in str(stopped.value)


def test_a_check_stopped_at_the_mount_step_never_says_turn_the_hand(tmp_path, monkeypatch):
    """The check has its own mount step, after its measurement passed the same gate with the same mount:
    turning the hand would make it wrong."""
    import json
    from hand_study import night
    with pytest.raises(night.MountStop) as stopped:
        _baseline(tmp_path, monkeypatch, {"model": "orcahand-right", "side": "right"}, 9.49,
                  steps=[{"name": "mount", "kind": "mount"}, {"name": "check", "kind": "check"}])
    assert str(stopped.value) == ("The check stopped at the mount step (fit 9.5 px, limit 6 px), but the measurement "
                                  "passed it minutes earlier: don't turn the hand, tell Diego.")
    assert json.loads((tmp_path / "mount_t.json").read_text())["run_kind"] == "check"


def test_a_mount_stop_reads_as_the_operator_s_text_and_its_record(tmp_path):
    """What the console reads of a run that stopped at the mount gate: the night's state (error and
    mount_stop, as Night.run saves a MountStop), never 'the run failed: Abort(...)'."""
    import json
    from hand_study import night, run_hand
    record = {"mount": [0.0] * 6, "rms_px": 9.49, "side": "right", "baseline_max_px": 6.0, "passed": False,
              "stopped_by": ["rms_gate"]}
    text = night.mount_stop_text(record)
    (tmp_path / "night").mkdir()
    (tmp_path / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": [{"name": "mount", "kind": "mount"}]}))
    (tmp_path / "night" / "t.state.json").write_text(json.dumps(
        {"state": "aborted", "error": text, "mount_stop": record, "done": {}}))
    assert run_hand._finished(run_hand.night_files(tmp_path)[1]) == text
    assert run_hand.mount_stop(tmp_path) == {**record, "text": text}
    assert run_hand.outcome(tmp_path)["why"] == text and not run_hand.outcome(tmp_path)["successful"]
    (tmp_path / "night" / "t.state.json").write_text(json.dumps({"state": "aborted", "error": "Abort('x')", "done": {}}))
    assert run_hand.mount_stop(tmp_path) is None


@pytest.mark.parametrize("side", ["left", "right"])
def test_a_hand_the_right_way_round_runs_and_records_its_side(side, tmp_path, monkeypatch):
    # the worst successful skin-era baseline on file: 3.36 px
    m = _baseline(tmp_path, monkeypatch, {"model": f"orcahand-{side}", "side": side}, 3.36)
    assert (m["side"], m["baseline_max_px"], m["rms_px"], m["passed"]) == (side, 6.0, 3.36, True)


def test_the_baseline_limits_are_per_side_and_checked(tmp_path, monkeypatch):
    import shutil
    import yaml
    from visual_calibration.rig_config import RigConfig, RigConfigError, get_rig_path
    rig = RigConfig.load()
    assert (rig.baseline_max_px("left"), rig.baseline_max_px("right")) == (6.0, 6.0)
    monkeypatch.setitem(rig.raw, "hand_study", {**rig.raw["hand_study"], "baseline_max_px": {"left": 7.0}})
    assert (rig.baseline_max_px("left"), rig.baseline_max_px("right")) == (7.0, 6.0)    # a side not named: default
    path = tmp_path / "rig"
    shutil.copytree(get_rig_path(), path)
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    cfg["hand_study"]["baseline_max_px"] = {"left": 0}
    (path / "config.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(RigConfigError, match="hand_study.baseline_max_px"):
        RigConfig.load(path=str(path))


def test_a_run_records_the_side_and_urdf_it_fits(monkeypatch):
    """run.yaml names the side and URDF every solve of the run fits (estimate.run_side reads it first),
    from the run's config: a left hand's model is a left hand's, whatever its name says."""
    import json
    from types import SimpleNamespace
    import yaml
    from orca_core import hand_store
    from hand_study import estimate, paths, run_hand
    folder = hand_store.hand_dir("ser-0011")
    folder.mkdir(parents=True)
    (folder / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": "ser-0011", "model": "orcahand-left"}))

    def fake_run(cmd, cwd=None, env=None, check=False, **kw):           # the planner and the dry night
        if "hand_study.night_quick" in cmd:
            run, tag = Path(env[paths.RUN_ENV]), cmd[cmd.index("hand_study.night_quick") + 1]
            (run / "night").mkdir(parents=True, exist_ok=True)
            (run / "night" / f"{tag}.json").write_text(json.dumps({"steps": []}))
        return SimpleNamespace(returncode=0)
    monkeypatch.setattr(run_hand.subprocess, "run", fake_run)
    run, _ = run_hand.main("ser-0011", None, 0, "grabcut", "all", 1.0, None, True)
    info = paths.run_info(run)
    assert (info["model"], info["side"], info["urdf"]) == ("orcahand-left", "left", "orcahand_left.urdf")
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"model": "orcahand-mock", "side": "left"})
    assert estimate.run_side() == "left"                                   # the recorded side, not the name's
