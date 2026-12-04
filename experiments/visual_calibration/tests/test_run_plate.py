"""The plate a run's solves mask with is the one on the turntable when its photos were taken: recorded
in run.yaml at the run's start (paths.new_run), preferred by the solve (estimate.run_plate), the rig's
plate now only for runs from before the record, STUDY_PLATE_MODEL to re-solve an old run explicitly.
3 Dec review: a rev7 (white) run re-solved after the switch to rev9 silently got rev9's r 125."""
import pytest
import yaml

from hand_study import estimate, paths
from visual_calibration.rig_config import RigConfig, RigConfigError

REV7 = {"radius_mm": 110.0, "z_under_mm": -6.0}
REV9 = {"radius_mm": 125.0, "z_under_mm": -6.0}


def set_plate(model: str) -> RigConfig:
    """The connected rig's rig.yaml says plate.model `model` (as the rev9 switch on 3 Dec did)."""
    rig = RigConfig.load()
    doc = yaml.safe_load(open(rig.local_path)) or {}
    doc["plate"] = {"model": model}
    open(rig.local_path, "w").write(yaml.safe_dump(doc))
    return RigConfig.load()


@pytest.fixture(autouse=True)
def no_override(monkeypatch, orca_home):
    monkeypatch.delenv(estimate.PLATE_MODEL_ENV, raising=False)
    monkeypatch.setattr(estimate, "_PLATE_FALLBACK_SAID", set())


def test_a_run_records_the_plate_on_the_turntable_at_its_start():
    run = paths.new_run(RigConfig.load(), "ser-0001", protocol="night_quick")
    assert paths.run_info(run)["plate"] == {"model": "rev7", "outline": REV7}
    run = paths.new_run(set_plate("rev9"), "ser-0001", protocol="night_quick")
    assert paths.run_info(run)["plate"] == {"model": "rev9", "outline": REV9}
    run = paths.new_run(set_plate("none"), "ser-0001", protocol="night_quick")
    assert paths.run_info(run)["plate"] == {"model": "none", "outline": None}


def test_a_solve_uses_the_run_s_plate_not_the_rig_s_now(capsys):
    run = paths.new_run(RigConfig.load(), "ser-0001", protocol="night_quick", tag="white")   # rev7 on
    rig = set_plate("rev9")                                                                  # then rev9
    assert estimate.run_plate(rig, paths.run_info(run)) == (REV7, "run.yaml (plate rev7)")
    later = paths.new_run(rig, "ser-0001", protocol="night_quick", tag="green")
    assert estimate.run_plate(rig, paths.run_info(later))[0] == REV9
    none = paths.new_run(set_plate("none"), "ser-0001", tag="bare")
    assert estimate.run_plate(rig, paths.run_info(none))[0] is None, "no plate recorded as no plate"
    assert capsys.readouterr().out == "", "nothing to say when the run recorded its plate"


def test_a_run_from_before_the_record_falls_back_to_the_rig_s_plate_said_once(capsys):
    run = paths.new_run(set_plate("rev9"), "ser-0001", tag="old")
    info = {k: v for k, v in paths.run_info(run).items() if k != "plate"}
    rig = RigConfig.load()
    assert estimate.run_plate(rig, info) == (REV9, "the rig's plate now (plate rev9)")
    assert estimate.run_plate(rig, info)[0] == REV9
    out = capsys.readouterr().out
    assert out.count("has no plate in its run.yaml") == 1 and "old" in out and estimate.PLATE_MODEL_ENV in out
    assert estimate.run_plate(rig, {})[0] == REV9 and capsys.readouterr().out == "", "outside a run: no run to warn of"


def test_an_override_that_differs_from_the_record_is_said(monkeypatch, capsys):
    rig = RigConfig.load()
    recorded = paths.run_info(paths.new_run(rig, "ser-0001", tag="white"))                 # rev7
    monkeypatch.setenv(estimate.PLATE_MODEL_ENV, "rev7")
    assert estimate.run_plate(rig, recorded)[0] == REV7 and capsys.readouterr().out == "", "agrees: nothing said"
    monkeypatch.setenv(estimate.PLATE_MODEL_ENV, "rev9")
    assert estimate.run_plate(rig, recorded)[0] == REV9 and estimate.run_plate(rig, recorded)[0] == REV9
    out = capsys.readouterr().out
    assert out.count("recorded plate rev7, but STUDY_PLATE_MODEL=rev9") == 1


def test_an_explicit_plate_model_re_solves_an_old_run_with_it(monkeypatch):
    rig = set_plate("rev9")
    old = {k: v for k, v in paths.run_info(paths.new_run(rig, "ser-0001", tag="old")).items() if k != "plate"}
    recorded = paths.run_info(paths.new_run(rig, "ser-0001", tag="rec"))
    monkeypatch.setenv(estimate.PLATE_MODEL_ENV, "rev7")
    assert estimate.run_plate(rig, old) == (REV7, "STUDY_PLATE_MODEL=rev7")
    assert estimate.run_plate(rig, recorded)[0] == REV7, "the override wins over the record too"
    monkeypatch.setenv(estimate.PLATE_MODEL_ENV, "none")
    assert estimate.run_plate(rig, old)[0] is None
    monkeypatch.setenv(estimate.PLATE_MODEL_ENV, "rev8")                 # a model without an outline
    with pytest.raises(RigConfigError, match="no outline"):
        estimate.run_plate(rig, old)


def test_a_malformed_recorded_plate_is_refused_not_used():
    rig = RigConfig.load()
    with pytest.raises(RigConfigError, match="radius_mm"):
        estimate.run_plate(rig, {"plate": {"model": "rev7", "outline": {"radius_mm": -1}}})
    with pytest.raises(RigConfigError, match="radius_mm"):
        estimate.run_plate(rig, {"plate": {"model": "rev7", "outline": "r110"}})


def test_a_resumed_run_keeps_its_plate(monkeypatch):
    """run_hand.go rewrites run.yaml when it (re)starts the night: the plate stays as recorded."""
    from hand_study import run_hand
    run = paths.new_run(RigConfig.load(), "ser-0001", protocol="night_quick", tag="t", model="orcahand-right")
    set_plate("rev9")
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text('{"sessions": [], "steps": []}')
    monkeypatch.setattr(run_hand.remote, "enabled", lambda env=None: False)
    monkeypatch.setattr(run_hand, "run_env", lambda run, cfg: {})
    monkeypatch.setattr(run_hand, "watch_workers", lambda *a: None)
    monkeypatch.setattr(run_hand.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(SystemExit("stop here")))
    with pytest.raises(SystemExit):
        run_hand.go(run, 0, "grabcut", 1.0)
    assert paths.run_info(run)["plate"] == {"model": "rev7", "outline": REV7}


def test_study_fit_masks_with_the_run_s_plate_and_says_where_it_came_from(uncalibrated, monkeypatch):
    from visual_calibration.hand_model import description_root
    if description_root() is None:
        pytest.skip("orcahand_description checkout not found")
    monkeypatch.setattr(type(uncalibrated), "load_calibration", lambda self: {})
    monkeypatch.setattr(estimate, "rig_at", lambda at="": uncalibrated)                   # the rig says rev7
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"model": "orcahand-right", "tag": "g",
                                                                "plate": {"model": "rev9", "outline": REV9}})
    f = estimate.StudyFit(spacing=6.0)
    assert f.plate == REV9 and f.plate_from == "run.yaml (plate rev9)"
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"model": "orcahand-right", "tag": "w"})
    f = estimate.StudyFit(spacing=6.0)
    assert f.plate == REV7 and f.plate_from == "the rig's plate now (plate rev7)"
