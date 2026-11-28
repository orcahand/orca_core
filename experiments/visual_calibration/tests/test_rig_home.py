"""The rig's own files live in its folder under ORCA_HOME, named by its board; the config stays in the repo."""
import logging
import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from visual_calibration import rig_home
from visual_calibration.rig_config import RigConfig, get_rig_path
from visual_calibration.turntable import Turntable


def test_rig_id_is_the_rig_id_else_the_usb_serial(orca_home):
    assert rig_home.rig_id("0123456789ABCDEF", "rig-1") == "rig-1"
    assert rig_home.rig_id("0123456789ABCDEF", "ser-0001") == "0123456789ABCDEF"     # a hand's serial is no rig id
    assert rig_home.remember("0123456789ABCDEF", "rig-2") == "rig-2"
    assert rig_home.rig_id("0123456789ABCDEF") == "rig-2"                            # offline, from the pinned serial
    assert rig_home.rig_dir("rig-2") == orca_home / "rigs" / "rig-2"
    with pytest.raises(rig_home.RigIdError):
        rig_home.rig_id(None, "ser-0001")
    with pytest.raises(rig_home.RigIdError):
        rig_home.rig_dir("../x")


def test_the_rig_s_calibrations_go_to_its_folder(orca_home, tmp_path, caplog):
    rig = RigConfig.load()
    serial = rig.raw["turntable"]["board"]["usb_serial"]
    assert rig.home == str(orca_home / "rigs" / serial)
    assert RigConfig.load(rig_id="rig-3").home == str(orca_home / "rigs" / "rig-3")
    checkout = tmp_path / "checkout"
    shutil.copytree(get_rig_path(), checkout)
    (checkout / "calibration.yaml").write_text("calibrated_at: '2026-11-01T00:00:00'\nhistory: []\n")
    rig = RigConfig.load(path=str(checkout))
    assert rig.calibration_path == str(checkout / "calibration.yaml")      # a rig copy keeps its own files
    rig.home = str(orca_home / "rigs" / "rig-3")
    with caplog.at_level(logging.WARNING):
        assert rig.load_calibration()["calibrated_at"] == "2026-11-01T00:00:00"     # left in the checkout: read
    assert "move it there" in caplog.text
    rig.save_calibration({"calibrated_at": "2026-11-23T00:00:00"})
    assert rig.calibration_path == str(orca_home / "rigs" / "rig-3" / "calibration.yaml")
    assert yaml.safe_load((checkout / "calibration.yaml").read_text())["calibrated_at"] == "2026-11-01T00:00:00"
    assert rig.load_calibration()["history"][0]["calibrated_at"] == "2026-11-01T00:00:00"


def test_the_motor_calibration_is_saved_to_the_rig_s_folder(tmp_path):
    left, own = tmp_path / "left.yaml", tmp_path / "rig" / "turntable_calibration.yaml"
    left.write_text("zero_in_turn_deg: 10.0\n")
    t = Turntable.open(RigConfig.load().raw["turntable"], mock=True, calibration_path=str(left), save_path=str(own))
    try:
        cal = t.calibrate(save=True)
    finally:
        t.close()
    assert yaml.safe_load(own.read_text())["zero_motor_deg"] == cal["zero_motor_deg"]
    assert left.read_text() == "zero_in_turn_deg: 10.0\n"


RIG_SERIAL = "7F08DF9450304C43552E3120FF031C207F08DF9450304C43552E3120FF031C20"
LOCAL = {"cameras": {"a": {"mount": {"distance": 270.0, "height": 260.0, "tilt": 7.0},
                           "uvc": {"device": {"serial": "1D026354"}}},
                     "b": {"uvc": {"device": {"serial": "81EF970C"}, "absolute_focus": 21}}},
         "turntable": {"board": {"usb_serial": RIG_SERIAL}}}


def test_a_rig_s_own_values_lie_over_the_checkout_s_config(orca_home):
    """26 Nov: the rig's serials, mount and board edited into the tracked config.yaml. They belong in
    the rig's rig.yaml; the checkout stays the design's, and the rig is found from that file."""
    tracked = RigConfig.load()
    folder = rig_home.rig_dir(RIG_SERIAL)
    folder.mkdir(parents=True)
    (folder / "rig.yaml").write_text(yaml.safe_dump(LOCAL))
    rig = RigConfig.load(rig_id=RIG_SERIAL)
    assert rig.home == str(folder) and rig.local == LOCAL and rig.local_path == str(folder / "rig.yaml")
    a, b = rig.cameras["a"], rig.cameras["b"]
    assert (a["mount"]["distance"], a["mount"]["height"], a["mount"]["tilt"]) == (270.0, 260.0, 7.0)
    assert a["mount"]["options"] == tracked.cameras["a"]["mount"]["options"]          # the rest as in config.yaml
    assert a["uvc"]["device"] == {"vendor": 1133, "product": 2142, "serial": "1D026354"}
    assert b["uvc"]["absolute_focus"] == 21 and b["uvc"]["auto_focus"] == tracked.cameras["b"]["uvc"]["auto_focus"]
    assert rig.raw["camera"] is rig.cameras["a"] or rig.raw["camera"] == a              # camera "a"'s single-camera alias
    assert rig.raw["turntable"]["board"]["usb_serial"] == RIG_SERIAL
    assert rig.nominal_of("a")["position"][0] == 270.0 + a["mount"]["lens_offset"][0]
    assert rig_home.rig_id(RIG_SERIAL) == RIG_SERIAL and rig.tracked["cameras"]["a"]["mount"]["distance"] != 270.0
    assert RigConfig.load(rig_id="rig-2").local == {}                                   # another rig: its own (none)
    rig_home.rig_dir("rig-2").mkdir(parents=True)
    (rig_home.rig_dir("rig-2") / "rig.yaml").write_text(yaml.safe_dump({"id": "rig-2", "usb_serial": "X"}))
    assert rig_home.local_rig_id() is None                                              # two rigs: named, or pinned
    assert RigConfig.load(rig_id=RIG_SERIAL).cameras["a"]["mount"]["distance"] == 270.0


@pytest.mark.no_rig
def test_the_one_rig_yaml_here_does_not_beat_the_board_turntable_yaml_pins(orca_home, monkeypatch):
    """Review 26 Nov: with no id given the one rig folder on this computer was taken even when
    turntable.yaml pins another rig's board. It is taken when nothing is pinned or it is the pinned
    board's (its folder, its board_serials); else the pinned board's folder, and the doctor says why.
    The tracked turntable.yaml pins no board (27 Nov): a checkout that pins one is made here."""
    from visual_calibration import doctor, rig_config
    pin = "PINNEDBOARD0001"
    read_tracked = rig_config._read_tracked

    def pinned(path):
        raw = read_tracked(path)
        raw["turntable"]["board"]["usb_serial"] = pin
        return raw
    assert RigConfig.load().home is None                               # no pin, no rig folder: no id
    monkeypatch.setattr(rig_config, "_read_tracked", pinned)
    folder = rig_home.rig_dir(RIG_SERIAL)
    folder.mkdir(parents=True)
    (folder / "rig.yaml").write_text(yaml.safe_dump(LOCAL))           # names its own board, not the pinned one
    rig = RigConfig.load()
    assert rig.home == str(rig_home.rig_dir(pin)) and rig.local == {}
    said = rig_config.local_rig_mismatch(rig.tracked)
    assert said and RIG_SERIAL in said and pin in said
    r = doctor.check_rig_local(doctor.Probe(rig=RigConfig.load))
    assert r["status"] == "warn" and RIG_SERIAL in r["detail"] and "board.usb_serial" in r["fix"]
    unpinned = {**rig.tracked, "turntable": {**rig.tracked["turntable"], "board": {"usb_serial": None}}}
    assert rig_config._home_of(unpinned, None) == str(folder) and rig_config.local_rig_mismatch(unpinned) is None
    (folder / "rig.yaml").write_text(yaml.safe_dump({**LOCAL, "turntable": {"board": {"usb_serial": pin}}}))
    rig = RigConfig.load()                                             # the pinned board's rig: found here
    assert rig.home == str(folder) and rig.cameras["a"]["mount"]["distance"] == 270.0
    assert doctor.check_rig_local(doctor.Probe(rig=RigConfig.load))["status"] == "ok"
    assert doctor.check_rig_local(doctor.Probe(rig=lambda: RigConfig.load(rig_id="rig-9")))["status"] == "ok", \
        "a rig named is never second-guessed"
    monkeypatch.setattr(rig_config, "_read_tracked", read_tracked)
    assert RigConfig.load().home == str(folder)                        # the tracked file: the one rig.yaml here


def test_a_rig_sets_its_cameras_image_up_in_its_rig_yaml(orca_home):
    """Review 26 Nov: config.yaml had no image_up, so a rig.yaml's was refused as a key it lacks."""
    from visual_calibration.overlay import camera_model
    base = RigConfig.load(rig_id="rig-6")
    assert {c: base.cameras[c]["image_up"] for c in ("a", "b")} == {"a": "+x", "b": "+x"}
    folder = rig_home.rig_dir("rig-6")
    folder.mkdir(parents=True)
    (folder / "rig.yaml").write_text(yaml.safe_dump({"cameras": {"b": {"image_up": "-x"}}}))
    rig = RigConfig.load(rig_id="rig-6")
    assert rig.cameras["b"]["image_up"] == "-x" and rig.cameras["a"]["image_up"] == "+x"
    turned, plain = camera_model(rig, "b")[1].rotation, camera_model(base, "b")[1].rotation
    assert np.allclose(turned[:, 2], plain[:, 2]) and np.allclose(turned[:, 0], -plain[:, 0]), "rolled half a turn"


@pytest.mark.parametrize("local, match", [
    ({"camras": {"a": {}}}, "camras is not in the rig's config.yaml"),
    ({"cameras": {"c": {"enabled": True}}}, "cameras.c is not in"),
    ({"cameras": {"a": {"mount": {"distance": "270"}}}}, r"cameras.a.mount.distance is text \('270'\); config.yaml has number"),
    ({"cameras": {"a": {"mount": {"distance": 275.0}}}}, r"cameras.a.mount.distance 275 is not a hole.*\(with .*rig.yaml\)"),
    ({"cameras": {"a": {"uvc": {"device": {"serial": ["x"]}}}}}, "must be a plain value"),
    ({"turntable": {"board": {"usb_serial": {"a": 1}}}}, "usb_serial must be a plain value, not mapping"),
])
def test_a_rig_s_own_values_are_checked(orca_home, local, match):
    from visual_calibration.rig_config import RigConfigError
    folder = rig_home.rig_dir("rig-1")
    folder.mkdir(parents=True)
    (folder / "rig.yaml").write_text(yaml.safe_dump({"id": "rig-1", **local}))
    with pytest.raises(RigConfigError, match=match):
        RigConfig.load(rig_id="rig-1")


def test_saved_values_merge_into_the_rig_s_file(orca_home):
    from visual_calibration.rig_config import RigConfigError
    rig_home.remember("USB1", "rig-1")                          # a board with a rig ID: rig.yaml {id, usb_serial}
    rig = RigConfig.load(rig_id="rig-1")
    path = rig.save_local({"cameras": {"b": {"uvc": {"absolute_focus": 21, "absolute_exposure_time": 300}}}})
    rig.save_local({"cameras": {"b": {"uvc": {"absolute_focus": 25}}, "a": {"mount": {"distance": 270.0}}}})
    doc = yaml.safe_load(open(path))
    assert doc["id"] == "rig-1" and doc["usb_serial"] == "USB1"                 # kept
    assert {k: v for k, v in doc.items() if k not in ("id", "usb_serial")} == {"cameras": {"b": {"uvc": {"absolute_focus": 25, "absolute_exposure_time": 300}},
                                            "a": {"mount": {"distance": 270.0}}}}
    with pytest.raises(RigConfigError, match="not a hole.*nothing written"):
        rig.save_local({"cameras": {"a": {"mount": {"height": 255.0}}}})
    assert yaml.safe_load(open(path)) == doc
    rig_home.remember("USB2", "rig-1")                           # the board's USB serial changes: values kept
    assert yaml.safe_load(open(path))["cameras"] == doc["cameras"]
    assert RigConfig.load(rig_id="rig-1").cameras["a"]["mount"]["distance"] == 270.0
    assert rig_home.rig_id(RIG_SERIAL) == RIG_SERIAL
    RigConfig.load(rig_id="rig-1").save_local({"turntable": {"board": {"usb_serial": RIG_SERIAL}}})
    assert rig_home.rig_id(RIG_SERIAL) == "rig-1"                # found by the board serial its values name


def test_the_rig_s_edits_in_the_checkout_move_to_its_rig_yaml(tmp_path):
    """The 26 Nov edits of config.yaml and turntable.yaml, against git HEAD, become the rig's rig.yaml."""
    import subprocess
    from visual_calibration import rig_local
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path)
    head = {n: (path / n).read_text() for n in ("config.yaml", "turntable.yaml")}
    cfg, table = yaml.safe_load(head["config.yaml"]), yaml.safe_load(head["turntable.yaml"])
    cfg["cameras"]["a"]["mount"].update(distance=270.0, height=260.0, tilt=7.0)
    cfg["cameras"]["a"]["uvc"]["device"]["serial"] = "1D026354"
    cfg["cameras"]["b"]["uvc"].update(absolute_focus=21, absolute_exposure_time=300)
    table["board"]["usb_serial"] = RIG_SERIAL
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    (path / "turntable.yaml").write_text(yaml.safe_dump(table, sort_keys=False))

    def git(cmd, **kw):
        assert cmd[:4] == ["git", "-C", str(path), "show"]
        return subprocess.CompletedProcess(cmd, 0, head[cmd[4].split("./")[1]], "")
    edits = rig_local.checkout_edits(str(path), run=git)
    assert edits == {"cameras": {"a": {"mount": {"distance": 270.0, "height": 260.0, "tilt": 7.0},
                                       "uvc": {"device": {"serial": "1D026354"}}},
                                 "b": {"uvc": {"absolute_focus": 21, "absolute_exposure_time": 300}}},
                     "turntable": {"board": {"usb_serial": RIG_SERIAL}}}
    rig = RigConfig.load(path=str(path))
    rig.save_local(edits)
    for n, text in head.items():                                  # the checkout put back: the same rig
        (path / n).write_text(text)
    back = RigConfig.load(path=str(path))
    assert back.cameras["a"]["mount"]["distance"] == 270.0 and back.raw["turntable"]["board"]["usb_serial"] == RIG_SERIAL
    assert back.cameras["b"]["uvc"]["absolute_focus"] == 21


def test_the_import_checks_against_git_head_so_the_rig_loads_once_the_checkout_is_put_back(tmp_path, monkeypatch):
    """Review 26 Nov: the import validated rig.yaml against the edited checkout, so a key that only
    the edited config.yaml has went in, and after `git checkout --` the rig no longer loaded."""
    import subprocess
    from visual_calibration import rig_local
    from visual_calibration.rig_config import RigConfigError
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path)
    head = {n: (path / n).read_text() for n in ("config.yaml", "turntable.yaml")}
    cfg = yaml.safe_load(head["config.yaml"])
    cfg["cameras"]["a"]["mount"]["distance"] = 270.0
    cfg["cameras"]["a"]["mount"]["rail"] = "long"                # a key HEAD's config.yaml lacks
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))

    def git(cmd, **kw):
        return subprocess.CompletedProcess(cmd, 0, head[cmd[4].split("./")[1]], "")
    load = RigConfig.load
    monkeypatch.setattr(rig_local, "RigConfig", type("Rig", (), {"load": staticmethod(lambda: load(path=str(path)))}))
    with pytest.raises(SystemExit, match="(?s)cameras.a.mount.rail is not in.*git HEAD"):
        rig_local.main(["--import-from-checkout"], run=git)
    assert not (path / "rig.yaml").exists(), "nothing written"
    with pytest.raises(RigConfigError, match="rail is not in"):
        load(path=str(path)).save_local({"cameras": {"a": {"mount": {"rail": "long"}}}},
                                                   tracked=rig_local.head_tracked(str(path), run=git))
    del cfg["cameras"]["a"]["mount"]["rail"]
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    assert rig_local.main(["--import-from-checkout"], run=git) == 0
    (path / "config.yaml").write_text(head["config.yaml"])        # git checkout --
    assert load(path=str(path)).cameras["a"]["mount"]["distance"] == 270.0


def test_tuned_camera_controls_in_the_rig_s_folder_replace_the_config_s(orca_home):
    from visual_calibration.rig_config import save_rig_local_uvc, RigConfigError
    base = RigConfig.load(rig_id="rig-4")
    assert rig_home.remember("0123456789ABCDEF", "rig-4") == "rig-4"
    path = save_rig_local_uvc(base, {"b": {"absolute_focus": 21, "absolute_exposure_time": 300}})
    assert path == str(orca_home / "rigs" / "rig-4" / "rig.yaml")
    doc = yaml.safe_load(open(path).read())
    assert doc["usb_serial"] == "0123456789ABCDEF", "the board's serial is kept beside them"
    rig = RigConfig.load(rig_id="rig-4")
    assert rig.cameras["b"]["uvc"]["absolute_focus"] == 21 and rig.cameras["b"]["uvc"]["absolute_exposure_time"] == 300
    assert rig.cameras["b"]["uvc"]["gain"] == 0, "every other control stays config.yaml's"
    assert rig.cameras["a"]["uvc"] == base.cameras["a"]["uvc"]
    assert RigConfig.load(rig_id="rig-5").cameras["b"]["uvc"] == base.cameras["b"]["uvc"], "another rig: its own"
    staged = RigConfig.load(rig_id="rig-4", uvc={"a": {"absolute_focus": 40}, "b": {"absolute_focus": 30}})
    assert staged.cameras["a"]["uvc"]["absolute_focus"] == 40 and staged.raw["camera"]["uvc"]["absolute_focus"] == 40
    assert (staged.cameras["b"]["uvc"]["absolute_focus"], staged.cameras["b"]["uvc"]["absolute_exposure_time"]) == (30, 300), \
        "staged over rig.yaml over config.yaml"
    assert staged.reload().cameras["b"]["uvc"]["absolute_focus"] == 30, "reloaded as it was loaded"
    assert RigConfig.load(rig_id="rig-4").local["cameras"]["b"]["uvc"] == {"absolute_focus": 21, "absolute_exposure_time": 300}
    rig_home.remember("FEDCBA9876543210", "rig-4")                     # the board swapped: the tuned values stay
    assert RigConfig.load(rig_id="rig-4").cameras["b"]["uvc"]["absolute_focus"] == 21
    with pytest.raises(RigConfigError, match="keeps only"):
        save_rig_local_uvc(base, {"a": {"gain": 3}})


BOARD = "0123456789ABCDEF0123456789ABCDEF"
RIG_YAML = f"""# this rig's own values
cameras:
  b:
    uvc:
      absolute_focus: 21          # tuned on the tower
turntable:
  board:
    usb_serial: "{BOARD}"   # this rig's board
"""


def filed_by_usb_serial(orca_home, runs=("20261101-000000",), ended=True):
    """A rig filed under its board's USB serial, as one is before its board has a rig ID: its rig.yaml
    (with comments), a calibration, a session, and runs of ser-0001."""
    folder = rig_home.rig_dir(BOARD)
    (folder / "sessions" / "20261101-000000-rotation").mkdir(parents=True)
    (folder / "rig.yaml").write_text(RIG_YAML)
    (folder / "calibration.yaml").write_text("calibrated_at: '2026-11-01T00:00:00'\nhistory: []\n")
    for name in runs:
        run = folder / "runs" / "ser-0001" / name
        run.mkdir(parents=True)
        info = {"rig": BOARD, "hand": "ser-0001", **({"ended": "2026-11-01T01:00:00+0000"} if ended else {})}
        (run / "run.yaml").write_text(yaml.safe_dump(info))
    return folder


@pytest.mark.no_rig
def test_a_rig_moves_to_its_board_s_rig_id_and_its_old_id_still_finds_it(orca_home):
    from hand_study import paths, run_hand
    old = filed_by_usb_serial(orca_home)
    assert rig_home.rig_id(BOARD) == BOARD and RigConfig.load().home == str(old)
    out = rig_home.migrate(BOARD, "rig-1")
    new = orca_home / "rigs" / "rig-1"
    assert not old.exists() and (new / "calibration.yaml").is_file() and out["to"] == str(new)
    assert out["formerly"] == [BOARD] and out["usb_serial"] == BOARD and out["unfinished_runs"] == []
    text = (new / "rig.yaml").read_text()
    assert text.endswith(RIG_YAML) and "# tuned on the tower" in text, "the rig.yaml's comments are kept"
    assert (orca_home / "rigs" / "rig-1" / Path(out["backup"]).name).read_text() == RIG_YAML
    assert yaml.safe_load(text) == {**yaml.safe_load(RIG_YAML), "id": "rig-1", "usb_serial": BOARD, "formerly": [BOARD]}
    assert rig_home.rig_dir(BOARD) == rig_home.rig_dir("rig-1") == new
    assert rig_home.rig_id(BOARD) == rig_home.rig_id(BOARD, "rig-1") == rig_home.local_rig_id() == "rig-1"
    assert rig_home.remember(BOARD, "rig-1") == "rig-1" and (new / "rig.yaml").read_text() == text, \
        "the console's connect finds the board recorded: rig.yaml is not written again"
    for rig in (RigConfig.load(), RigConfig.load(rig_id="rig-1"), RigConfig.load(rig_id=BOARD)):
        assert rig.home == str(new) and rig.cameras["b"]["uvc"]["absolute_focus"] == 21
        assert rig.load_calibration()["calibrated_at"] == "2026-11-01T00:00:00"
        assert rig.raw["turntable"]["board"]["usb_serial"] == BOARD, "the board pin still marks the rig board"
    assert run_hand.hand_runs("ser-0001", BOARD) == run_hand.hand_runs("ser-0001", "rig-1") == \
        [new / "runs" / "ser-0001" / "20261101-000000"]
    assert paths.new_run(RigConfig.load(rig_id=BOARD), "ser-0001").parent == new / "runs" / "ser-0001"
    assert paths.run_info(run_hand.hand_runs("ser-0001")[0])["rig"] == "rig-1", "a new run names the new id"


@pytest.mark.no_rig
def test_a_board_given_a_rig_id_keeps_the_rig_its_usb_serial_is_filed_under(orca_home):
    """Provisioned after its rig was filed under its USB serial: the rig keeps its folder, no second
    one is started, its rig.yaml is not written again; once migrated, the rig ID is the rig's."""
    folder = filed_by_usb_serial(orca_home)
    assert rig_home.rig_id(BOARD, "rig-1") == rig_home.remember(BOARD, "rig-1") == BOARD
    assert not (orca_home / "rigs" / "rig-1").exists() and (folder / "rig.yaml").read_text() == RIG_YAML
    assert rig_home.rig_id("FEDCBA9876543210", "rig-2") == "rig-2", "a new board with a rig ID: a new rig"
    rig_home.migrate(BOARD, "rig-1")
    assert rig_home.rig_id(BOARD, "rig-1") == rig_home.rig_id(BOARD, "turntable-01") == "rig-1"
    rig_home.rig_dir("rig-3").mkdir()
    assert rig_home.rig_id(BOARD, "rig-3") == "rig-3", "a rig filed under the rig ID: that one"


@pytest.mark.no_rig
def test_a_migration_is_refused_when_it_could_lose_or_split_the_rig(orca_home):
    import os
    old = filed_by_usb_serial(orca_home, runs=("20261101-000000",), ended=False)
    before = sorted(p.relative_to(orca_home) for p in orca_home.rglob("*"))
    with pytest.raises(rig_home.RigIdError, match="did not end"):
        rig_home.migrate(BOARD, "rig-1")
    run = old / "runs" / "ser-0001" / "20261101-000000" / "run.yaml"
    run.write_text(yaml.safe_dump({"rig": BOARD, "hand": "ser-0001", "runner_pid": os.getpid()}))
    with pytest.raises(rig_home.RigIdError, match="still running"):
        rig_home.migrate(BOARD, "rig-1", allow_unfinished=True)
    with pytest.raises(rig_home.RigIdError, match="names board"):
        rig_home.migrate(BOARD, "rig-1", usb_serial="FEDCBA9876543210")
    rig_home.rig_dir("rig-1").mkdir()
    with pytest.raises(rig_home.RigIdError, match="exists"):
        rig_home.migrate(BOARD, "rig-1")
    rig_home.rig_dir("rig-1").rmdir()
    with pytest.raises(rig_home.RigIdError, match="no rig folder"):
        rig_home.migrate("rig-9", "rig-1")
    twin = rig_home.rig_dir("rig-3")
    twin.mkdir()
    (twin / "rig.yaml").write_text(yaml.safe_dump({"usb_serial": BOARD}))
    with pytest.raises(rig_home.RigIdError, match="one board, one rig folder"):
        rig_home.migrate(BOARD, "rig-1", allow_unfinished=True)
    (twin / "rig.yaml").unlink()
    twin.rmdir()
    assert sorted(p.relative_to(orca_home) for p in orca_home.rglob("*")) == before, "nothing changed"
    run.write_text(yaml.safe_dump({"rig": BOARD, "hand": "ser-0001", "runner_pid": 999999999}))
    plan = rig_home.migrate(BOARD, "rig-1", allow_unfinished=True, dry_run=True)
    assert plan["dry_run"] and [r["alive"] for r in plan["unfinished_runs"]] == [False] and old.is_dir()
    assert rig_home.migrate(BOARD, "rig-1", allow_unfinished=True)["unfinished_runs"][0]["runner_pid"] == 999999999


@pytest.mark.no_rig
def test_a_migration_whose_result_is_not_found_is_undone(orca_home, monkeypatch):
    old = filed_by_usb_serial(orca_home)
    monkeypatch.setattr(rig_home, "rig_id", lambda *a: "elsewhere")
    with pytest.raises(rig_home.RigIdError, match="not found"):
        rig_home.migrate(BOARD, "rig-1")
    assert old.is_dir() and not (orca_home / "rigs" / "rig-1").exists()
    assert sorted(p.name for p in old.iterdir()) == ["calibration.yaml", "rig.yaml", "runs", "sessions"]
    assert (old / "rig.yaml").read_text() == RIG_YAML


@pytest.mark.no_rig
def test_migrating_back_keeps_every_id_the_rig_had(orca_home):
    filed_by_usb_serial(orca_home)
    rig_home.migrate(BOARD, "rig-1")
    out = rig_home.migrate("rig-1", BOARD)
    old = orca_home / "rigs" / BOARD
    assert out["formerly"] == ["rig-1"] and rig_home.rig_dir("rig-1") == rig_home.rig_dir(BOARD) == old
    assert rig_home.rig_id(BOARD) == rig_home.rig_id(BOARD, "rig-1") == BOARD
    doc = yaml.safe_load((old / "rig.yaml").read_text())
    assert {k: v for k, v in doc.items() if k not in rig_home.RIG_FILE_KEYS} == yaml.safe_load(RIG_YAML)
    assert sorted(p.name for p in old.glob("rig.yaml.before-*"))[0].startswith("rig.yaml.before-")
    assert RigConfig.load().home == str(old)


@pytest.mark.no_rig
def test_an_id_two_rigs_say_they_had_finds_neither(orca_home):
    for rid in ("rig-1", "rig-2"):
        rig_home.rig_dir(rid).mkdir(parents=True)
        (rig_home.rig_dir(rid) / "rig.yaml").write_text(yaml.safe_dump({"formerly": ["OLDBOARD0001"]}))
    with pytest.raises(rig_home.RigIdError, match="several rigs"):
        rig_home.rig_dir("OLDBOARD0001")
    assert RigConfig.load(rig_id="OLDBOARD0001").home is None


@pytest.mark.no_rig
def test_the_command_line_shows_the_rigs_and_migrates(orca_home, capsys):
    import json
    filed_by_usb_serial(orca_home)
    assert rig_home.main(["show", "--usb-serial", BOARD, "--identity", "rig-1", "--rig-id", BOARD]) == 0
    shown = json.loads(capsys.readouterr().out)
    assert shown["rig_id"] == BOARD and shown["rig_dir"].endswith(BOARD)
    assert shown["rigs"] == [{"folder": BOARD, "rig_yaml": True, "id": None, "usb_serials": [BOARD], "formerly": [],
                              "files": ["calibration.yaml", "rig.yaml"], "sessions": 1, "runs": 1}]
    assert rig_home.main(["migrate", BOARD, "rig-1", "--dry-run"]) == 0
    assert json.loads(capsys.readouterr().out)["dry_run"] and rig_home.rig_dir(BOARD).name == BOARD
    assert rig_home.main(["migrate", BOARD, "rig-1"]) == 0
    capsys.readouterr()
    assert rig_home.main(["migrate", BOARD, "rig-1"]) == 1 and "refused" in capsys.readouterr().err
    assert rig_home.main(["show", "--usb-serial", BOARD]) == 0
    assert json.loads(capsys.readouterr().out)["rig_id"] == "rig-1"
