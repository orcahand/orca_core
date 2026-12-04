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


RIG_SERIAL = "FEED0000000000000000000000000001FEED0000000000000000000000000001"
LOCAL = {"cameras": {"a": {"mount": {"distance": 270.0, "height": 260.0, "tilt": 7.0},
                           "uvc": {"device": {"serial": "CAMA0001"}}},
                     "b": {"uvc": {"device": {"serial": "CAMB0002"}, "absolute_focus": 21}}},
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
    assert a["uvc"]["device"] == {"vendor": 1133, "product": 2142, "serial": "CAMA0001"}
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
    path = rig.save_local({"cameras": {"b": {"uvc": {"absolute_focus": 21, "gain": 2}}}})
    rig.save_local({"cameras": {"b": {"uvc": {"absolute_focus": 25}}, "a": {"mount": {"distance": 270.0}}}})
    doc = yaml.safe_load(open(path))
    assert doc["id"] == "rig-1" and doc["usb_serial"] == "USB1"                 # kept
    assert {k: v for k, v in doc.items() if k not in ("id", "usb_serial")} == {"cameras": {"b": {"uvc": {"absolute_focus": 25, "gain": 2}},
                                            "a": {"mount": {"distance": 270.0}}}}
    with pytest.raises(RigConfigError, match="not a hole.*nothing written"):
        rig.save_local({"cameras": {"a": {"mount": {"height": 255.0}}}})
    assert yaml.safe_load(open(path)) == doc
    with pytest.raises(rig_home.RigConflictError):              # another board says rig-1: never taken
        rig_home.remember("USB2", "rig-1")
    assert yaml.safe_load(open(path)) == doc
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
    cfg["cameras"]["a"]["uvc"]["device"]["serial"] = "CAMA0001"
    cfg["cameras"]["b"]["uvc"].update(absolute_focus=21, absolute_exposure_time=200)
    table["board"]["usb_serial"] = RIG_SERIAL
    (path / "config.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    (path / "turntable.yaml").write_text(yaml.safe_dump(table, sort_keys=False))

    def git(cmd, **kw):
        assert cmd[:4] == ["git", "-C", str(path), "show"]
        return subprocess.CompletedProcess(cmd, 0, head[cmd[4].split("./")[1]], "")
    edits = rig_local.checkout_edits(str(path), run=git)
    assert edits == {"cameras": {"a": {"mount": {"distance": 270.0, "height": 260.0, "tilt": 7.0},
                                       "uvc": {"device": {"serial": "CAMA0001"}}},
                                 "b": {"uvc": {"absolute_focus": 21, "absolute_exposure_time": 200}}},
                     "turntable": {"board": {"usb_serial": RIG_SERIAL}}}
    rig = RigConfig.load(path=str(path))
    rig.save_local(edits)
    for n, text in head.items():                                  # the checkout put back: the same rig
        (path / n).write_text(text)
    back = RigConfig.load(path=str(path))
    assert back.cameras["a"]["mount"]["distance"] == 270.0 and back.raw["turntable"]["board"]["usb_serial"] == RIG_SERIAL
    assert back.cameras["b"]["uvc"]["absolute_focus"] == 21
    assert back.cameras["b"]["uvc"]["absolute_exposure_time"] == 300 and "absolute_exposure_time" not in \
        yaml.safe_load((path / "rig.yaml").read_text())["cameras"]["b"]["uvc"], "the exposure is config.yaml's only"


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
    path = save_rig_local_uvc(base, {"b": {"absolute_focus": 21, "absolute_exposure_time": 100}})   # staged before 28 Nov
    assert path == str(orca_home / "rigs" / "rig-4" / "rig.yaml")
    doc = yaml.safe_load(open(path).read())
    assert doc["usb_serial"] == "0123456789ABCDEF", "the board's serial is kept beside them"
    rig = RigConfig.load(rig_id="rig-4")
    assert rig.cameras["b"]["uvc"]["absolute_focus"] == 21 and rig.cameras["b"]["uvc"]["absolute_exposure_time"] == 300, \
        "the focus the rig's, the exposure never: config.yaml's"
    assert rig.cameras["b"]["uvc"]["gain"] == 0, "every other control stays config.yaml's"
    assert rig.cameras["a"]["uvc"] == base.cameras["a"]["uvc"]
    assert RigConfig.load(rig_id="rig-5").cameras["b"]["uvc"] == base.cameras["b"]["uvc"], "another rig: its own"
    staged = RigConfig.load(rig_id="rig-4", uvc={"a": {"absolute_focus": 40}, "b": {"absolute_focus": 30}})
    assert staged.cameras["a"]["uvc"]["absolute_focus"] == 40 and staged.raw["camera"]["uvc"]["absolute_focus"] == 40
    assert (staged.cameras["b"]["uvc"]["absolute_focus"], staged.cameras["b"]["uvc"]["absolute_exposure_time"]) == (30, 300), \
        "staged over rig.yaml over config.yaml"
    assert staged.reload().cameras["b"]["uvc"]["absolute_focus"] == 30, "reloaded as it was loaded"
    assert RigConfig.load(rig_id="rig-4").local["cameras"]["b"]["uvc"] == {"absolute_focus": 21}
    with pytest.raises(rig_home.RigConflictError, match="replaces that one"):
        rig_home.remember("FEDCBA9876543210", "rig-4")                 # another board says rig-4: never taken
    assert yaml.safe_load(open(path).read())["usb_serial"] == "0123456789ABCDEF", "the rig's board is kept"
    assert RigConfig.load(rig_id="rig-4").cameras["b"]["uvc"]["absolute_focus"] == 21
    with pytest.raises(RigConfigError, match="keeps only"):
        save_rig_local_uvc(base, {"a": {"gain": 3}})


def test_an_exposure_a_tuning_left_in_rig_yaml_no_longer_wins(orca_home, caplog):
    """28 Nov: this rig's calibration wrote camera a's exposure 100 (10 ms) into its rig.yaml, and the
    hand photos came out half as bright. Loaded, it is config.yaml's 300; the next save drops it."""
    from visual_calibration import rig_config
    from visual_calibration.rig_config import save_rig_local_uvc
    assert rig_home.remember("0123456789ABCDEF", "rig-6") == "rig-6"
    path = orca_home / "rigs" / "rig-6" / "rig.yaml"
    doc = yaml.safe_load(path.read_text())
    doc["cameras"] = {"a": {"uvc": {"absolute_focus": 33, "absolute_exposure_time": 100}},
                      "b": {"uvc": {"absolute_exposure_time": 200}}}
    path.write_text(yaml.safe_dump(doc))
    rig_config._warned_fixed.clear()
    with caplog.at_level(logging.WARNING, logger="visual_calibration.rig_config"):
        rig = RigConfig.load(rig_id="rig-6")
        RigConfig.load(rig_id="rig-6")
    assert (rig.cameras["a"]["uvc"]["absolute_focus"], rig.cameras["a"]["uvc"]["absolute_exposure_time"]) == (33, 300)
    assert rig.cameras["b"]["uvc"]["absolute_exposure_time"] == 300
    assert len([r for r in caplog.records if "ignored" in r.getMessage()]) == 1, "said once"
    assert "cameras.a.uvc.absolute_exposure_time: 100" in caplog.text
    save_rig_local_uvc(rig, {"a": {"absolute_focus": 40}})
    doc = yaml.safe_load(path.read_text())
    assert doc["cameras"]["a"]["uvc"] == {"absolute_focus": 40} and doc["usb_serial"] == "0123456789ABCDEF"
    assert "b" not in doc["cameras"], "dropped from the file at the save, the block it leaves empty too"
    staged = RigConfig.load(rig_id="rig-6", uvc={"a": {"absolute_focus": 41, "absolute_exposure_time": 100}})
    assert (staged.cameras["a"]["uvc"]["absolute_focus"], staged.cameras["a"]["uvc"]["absolute_exposure_time"]) == (41, 300)
    assert staged.raw["camera"]["uvc"]["absolute_exposure_time"] == 300, "nor in the old camera: block"
    doc["cameras"]["a"]["uvc"]["auto_exposure_mode"] = 8                     # auto exposure: not a rig's either
    path.write_text(yaml.safe_dump(doc))
    assert RigConfig.load(rig_id="rig-6").cameras["a"]["uvc"]["auto_exposure_mode"] == 1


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


def filed_by_usb_serial(orca_home, rig_yaml=RIG_YAML, runs=("20261101-000000",)):
    """A rig filed under its board's USB serial, as one is before its board has a rig ID: its rig.yaml
    (`rig_yaml`, None: none), a calibration, a session, and runs of ser-0001."""
    folder = rig_home.rig_dir(BOARD)
    (folder / "sessions" / "20261101-000000-rotation").mkdir(parents=True)
    if rig_yaml is not None:
        (folder / "rig.yaml").write_text(rig_yaml)
    (folder / "calibration.yaml").write_text("calibrated_at: '2026-11-01T00:00:00'\nhistory: []\n")
    for name in runs:
        run = folder / "runs" / "ser-0001" / name
        run.mkdir(parents=True)
        (run / "run.yaml").write_text(yaml.safe_dump({"rig": BOARD, "hand": "ser-0001", "ended": "2026-11-01T01:00:00+0000"}))
    return folder


def tree(root):
    return sorted(str(p.relative_to(root)) for p in root.rglob("*"))


@pytest.mark.no_rig
def test_a_rig_takes_its_board_s_rig_id_in_place(orca_home):
    from hand_study import paths, run_hand
    folder = filed_by_usb_serial(orca_home)
    before = tree(orca_home)
    out = rig_home.adopt_id(BOARD, "rig-1")
    assert (out["id"], out["usb_serial"], out["folder"]) == ("rig-1", BOARD, str(folder))
    backup = Path(out["backup"])
    assert tree(orca_home) == sorted(before + [str(backup.relative_to(orca_home)), "rigs/rig-1"]), \
        "nothing moved: only a backup and the rigs/rig-1 tombstone added"
    assert backup.read_text() == RIG_YAML, "the backup is rig.yaml as it was"
    assert (folder / "rig.yaml").read_text() == f"id: rig-1\nusb_serial: {BOARD}\n\n" + RIG_YAML, "comments kept"
    assert rig_home.rig_dir("rig-1") == rig_home.rig_dir(BOARD) == folder
    assert rig_home.rig_id(BOARD) == rig_home.rig_id(BOARD, "rig-1") == rig_home.rig_id(BOARD, "turntable-01") == "rig-1"
    text = (folder / "rig.yaml").read_text()
    assert rig_home.remember(BOARD, "rig-1") == "rig-1" and (folder / "rig.yaml").read_text() == text, \
        "the console's connect finds the board recorded: rig.yaml is not written again"
    assert rig_home.local_rig_id() == BOARD and not (orca_home / "rigs" / "rig-1").is_dir()
    for rig in (RigConfig.load(), RigConfig.load(rig_id="rig-1"), RigConfig.load(rig_id=BOARD)):
        assert rig.home == str(folder) and rig.cameras["b"]["uvc"]["absolute_focus"] == 21
        assert rig.load_calibration()["calibrated_at"] == "2026-11-01T00:00:00"
        assert rig.raw["turntable"]["board"]["usb_serial"] == BOARD, "the board pin still marks the rig board"
    assert run_hand.hand_runs("ser-0001", BOARD) == run_hand.hand_runs("ser-0001", "rig-1") == \
        [folder / "runs" / "ser-0001" / "20261101-000000"]
    assert paths.new_run(RigConfig.load(rig_id="rig-1"), "ser-0001").parent == folder / "runs" / "ser-0001"
    assert rig_home.adopt_id(BOARD, "rig-1")["unchanged"], "taking it again changes nothing"


@pytest.mark.no_rig
@pytest.mark.parametrize("rig_yaml", [RIG_YAML, "hand_study:\n  mask_only_max: 0.3\n", None],
                         ids=["pinned", "no pin", "no rig.yaml"])
def test_a_board_given_a_rig_id_keeps_the_rig_its_usb_serial_is_filed_under(orca_home, rig_yaml):
    """Provisioned before its rig takes the ID: the rig keeps its folder (found by its rig.yaml's pin,
    else by its name), no second folder is started, rig.yaml is not written."""
    folder = filed_by_usb_serial(orca_home, rig_yaml=rig_yaml)
    before = tree(orca_home)
    assert rig_home.rig_id(BOARD, "rig-1") == rig_home.remember(BOARD, "rig-1") == BOARD
    assert tree(orca_home) == before and RigConfig.load(rig_id=rig_home.rig_id(BOARD, "rig-1")).home == str(folder)
    assert rig_home.rig_id("FEDCBA9876543210", "rig-2") == "rig-2", "a new board with a rig ID: a new rig"
    rig_home.adopt_id(BOARD, "rig-1", usb_serial=BOARD)
    assert rig_home.rig_id(BOARD, "rig-1") == rig_home.rig_id(BOARD) == "rig-1"
    added = set(tree(orca_home)) - set(before)
    assert rig_home.rig_dir("rig-1") == folder and not (orca_home / "rigs" / "rig-1").is_dir()
    assert {Path(a).name.split(".before-")[0] for a in added} <= {"rig.yaml", "rig-1"}, added


@pytest.mark.no_rig
def test_taking_a_rig_id_is_refused_when_it_could_mix_up_rigs(orca_home):
    folder = filed_by_usb_serial(orca_home)
    before = {p: p.read_bytes() for p in orca_home.rglob("*") if p.is_file()}
    with pytest.raises(rig_home.RigIdError, match="no rig ID"):
        rig_home.adopt_id(BOARD, "ser-0002")
    with pytest.raises(rig_home.RigIdError, match="names board"):
        rig_home.adopt_id(BOARD, "rig-1", usb_serial="FEDCBA9876543210")
    with pytest.raises(rig_home.RigIdError, match="no rig folder"):
        rig_home.adopt_id("rig-9", "rig-1")
    rig_home.rig_dir("rig-1").mkdir()
    with pytest.raises(rig_home.RigIdError, match="exists"):
        rig_home.adopt_id(BOARD, "rig-1")
    rig_home.rig_dir("rig-1").rmdir()
    other = rig_home.rig_dir("OTHERBOARD0001")
    other.mkdir()
    (other / "rig.yaml").write_text(yaml.safe_dump({"id": "rig-1", "usb_serial": "OTHERBOARD0001"}))
    with pytest.raises(rig_home.RigIdError, match="has the id rig-1 already"):
        rig_home.adopt_id(BOARD, "rig-1")
    (other / "rig.yaml").write_text(yaml.safe_dump({"usb_serial": BOARD}))
    with pytest.raises(rig_home.RigIdError, match="one board, one rig"):
        rig_home.adopt_id(BOARD, "rig-1")
    (other / "rig.yaml").unlink()
    other.rmdir()
    (folder / "rig.yaml").write_text(RIG_YAML.replace("# this rig", "id: rig-7\n# this rig", 1))
    with pytest.raises(rig_home.RigIdError, match="records the id rig-7 already"):
        rig_home.adopt_id(BOARD, "rig-1")
    (folder / "rig.yaml").write_text("hand_study:\n  mask_only_max: 0.3\n")
    for usb, said in ((None, "names no board"), ("FEDCBA9876543210", "must be the folder's name")):
        with pytest.raises(rig_home.RigIdError, match=said):
            rig_home.adopt_id(BOARD, "rig-1", usb_serial=usb)
    (folder / "rig.yaml").write_text("cameras: [\n")
    with pytest.raises(rig_home.RigConflictError, match="no readable YAML"):
        rig_home.adopt_id(BOARD, "rig-1")
    (folder / "rig.yaml").write_bytes(before[folder / "rig.yaml"])
    assert {p: p.read_bytes() for p in orca_home.rglob("*") if p.is_file()} == before, "nothing changed"
    assert rig_home.adopt_id(BOARD, "rig-1", dry_run=True)["new_rig_yaml"].endswith(RIG_YAML)
    assert {p: p.read_bytes() for p in orca_home.rglob("*") if p.is_file()} == before, "a dry run changes nothing"


@pytest.mark.no_rig
def test_an_id_that_is_not_found_afterwards_is_put_back(orca_home, monkeypatch):
    folder = filed_by_usb_serial(orca_home)
    monkeypatch.setattr(rig_home, "rig_id", lambda *a: "elsewhere")
    with pytest.raises(rig_home.RigIdError, match="not found"):
        rig_home.adopt_id(BOARD, "rig-1")
    assert (folder / "rig.yaml").read_text() == RIG_YAML and not list(folder.glob("*.before-*"))
    assert not list(folder.glob(".rig.yaml.*")), "no temp file left"


@pytest.mark.no_rig
@pytest.mark.parametrize("text, head", [
    (f"---\n# comment\nturntable:\n  board:\n    usb_serial: '{BOARD}'\n", f"---\nid: rig-1\nusb_serial: {BOARD}\n\n# comment\n"),
    (f"id: {BOARD}\nusb_serial: {BOARD}   # recorded by the console\ncameras:\n  b:\n    uvc:\n      absolute_focus: 21  # tuned\n",
     f"id: rig-1\nusb_serial: {BOARD}   # recorded by the console\ncameras:\n"),
], ids=["document marker", "id recorded by the console"])
def test_the_id_goes_into_rig_yaml_keeping_its_layout(orca_home, text, head):
    folder = filed_by_usb_serial(orca_home, rig_yaml=text)
    rig_home.adopt_id(BOARD, "rig-1")
    new = (folder / "rig.yaml").read_text()
    assert new.startswith(head) and yaml.safe_load(new) == {**yaml.safe_load(text), "id": "rig-1", "usb_serial": BOARD}
    assert rig_home.rig_dir("rig-1") == folder and RigConfig.load(rig_id="rig-1").home == str(folder)


@pytest.mark.no_rig
def test_an_id_two_folders_have_finds_neither(orca_home):
    for name in ("OLDBOARD0001", "OLDBOARD0002"):
        rig_home.rig_dir(name).mkdir(parents=True)
        (rig_home.rig_dir(name) / "rig.yaml").write_text(yaml.safe_dump({"id": "rig-1"}))
    with pytest.raises(rig_home.RigConflictError, match="several rig folders"):
        rig_home.rig_dir("rig-1")
    (rig_home.rigs_root() / "OLDBOARD0002" / "rig.yaml").unlink()
    (rig_home.rigs_root() / "rig-1").mkdir()
    with pytest.raises(rig_home.RigConflictError, match="several rig folders"):
        rig_home.rig_dir("rig-1")


@pytest.mark.no_rig
def test_the_command_line_shows_the_rigs_and_takes_an_id(orca_home, capsys):
    import json
    folder = filed_by_usb_serial(orca_home)
    assert rig_home.main(["show", "--usb-serial", BOARD, "--identity", "rig-1", "--rig-id", BOARD]) == 0
    shown = json.loads(capsys.readouterr().out)
    assert shown["rig_id"] == BOARD and shown["rig_dir"] == shown["rig_dir_of_rig_id"] == str(folder)
    assert shown["rigs"] == [{"folder": BOARD, "id": BOARD, "rig_yaml": True, "usb_serials": [BOARD],
                              "files": ["calibration.yaml", "rig.yaml"], "sessions": 1, "runs": 1}]
    assert rig_home.main(["adopt-id", BOARD, "rig-1", "--dry-run"]) == 0
    assert json.loads(capsys.readouterr().out)["dry_run"] and (folder / "rig.yaml").read_text() == RIG_YAML
    assert rig_home.main(["adopt-id", BOARD, "rig-1"]) == 0
    capsys.readouterr()
    assert rig_home.main(["adopt-id", BOARD, "rig-2"]) == 1 and "records the id rig-1" in capsys.readouterr().err
    assert rig_home.main(["show", "--usb-serial", BOARD]) == 0
    shown = json.loads(capsys.readouterr().out)
    assert shown["rig_id"] == "rig-1" and shown["rig_dir_of_rig_id"] == str(folder) and shown["rigs"][0]["id"] == "rig-1"


@pytest.mark.no_rig
def test_a_rig_yaml_that_does_not_parse_stops_every_lookup_loudly(orca_home):
    """Review 28 Nov: a typo in one rig.yaml made it name nothing, so its rig fell back to "no id"
    (or to another rig). Now every lookup that reads it refuses, and RigConfig says why."""
    from visual_calibration.rig_config import RigConfigError
    folder = filed_by_usb_serial(orca_home)
    rig_home.adopt_id(BOARD, "rig-1")
    (folder / "rig.yaml").write_text((folder / "rig.yaml").read_text() + "hand_study:\n  mask_only_max: 0.3\n   bad: [\n")
    for lookup in (lambda: rig_home.rig_dir("rig-1"), lambda: rig_home.rig_id(BOARD), lambda: rig_home.rig_id(BOARD, "rig-1"),
                   lambda: rig_home.remember(BOARD, "rig-1"), lambda: rig_home.rig_dir("rig-5")):
        with pytest.raises(rig_home.RigConflictError, match="no readable YAML"):
            lookup()
    for rid in ("rig-1", BOARD, None):
        with pytest.raises(RigConfigError, match="no readable YAML"):
            RigConfig.load(rig_id=rid)
    assert not issubclass(rig_home.RigConflictError, rig_home.RigIdError), "never taken for 'no id'"
    assert "no readable YAML" in rig_home.describe()[0]["error"]


@pytest.mark.no_rig
def test_a_rig_id_another_board_has_is_refused(orca_home):
    """Review 28 Nov: another board later given the same rig ID took the rig, and remember() wrote its
    USB serial over the rig's board."""
    folder = filed_by_usb_serial(orca_home)
    rig_home.adopt_id(BOARD, "rig-1")
    text = (folder / "rig.yaml").read_text()
    for other in ("FEDCBA9876543210", "AAAA0000BBBB1111"):
        with pytest.raises(rig_home.RigConflictError, match=f"board {other} says rig ID rig-1"):
            rig_home.rig_id(other, "rig-1")
        with pytest.raises(rig_home.RigConflictError):
            rig_home.remember(other, "rig-1")
    assert (folder / "rig.yaml").read_text() == text and rig_home.rig_id(BOARD, "rig-1") == "rig-1"
    assert rig_home.rig_id(None, "rig-1") == "rig-1", "the id alone (offline) still names the rig"
    assert rig_home.remember("FEDCBA9876543210", "rig-2") == "rig-2" and rig_home.rig_dir("rig-2").is_dir(), \
        "that board with its own rig ID: its own rig"


@pytest.mark.no_rig
def test_a_rig_that_takes_an_id_leaves_a_file_of_that_name_so_older_code_cannot_split_it(orca_home):
    """Review 28 Nov: code that does not read rig.yaml's id (plate-hold, rig-calibration) takes a board
    saying rig-1 for a new rig and starts rigs/rig-1/. A file there makes it fail loudly instead."""
    from orca_core.utils.utils import read_yaml
    folder = filed_by_usb_serial(orca_home)
    out = rig_home.adopt_id(BOARD, "rig-1")
    stone = orca_home / "rigs" / "rig-1"
    assert out["tombstone"] == str(stone) and stone.is_file()
    assert stone.read_text() == rig_home.tombstone_text("rig-1", BOARD) and BOARD in stone.read_text()
    with pytest.raises(NotADirectoryError):
        read_yaml(stone / "rig.yaml")                                   # what older code's remember() reads first
    with pytest.raises(FileExistsError):
        stone.mkdir(parents=True, exist_ok=True)                       # what it then makes
    assert rig_home.rig_dir("rig-1") == folder and rig_home.rig_id(BOARD, "rig-1") == "rig-1"
    assert [r["folder"] for r in rig_home.describe()] == [BOARD] and rig_home.local_rig_id() == BOARD
    assert rig_home.adopt_id(BOARD, "rig-1")["unchanged"] and stone.read_text() == rig_home.tombstone_text("rig-1", BOARD)
    stone.unlink()
    rig_home.adopt_id(BOARD, "rig-1")                                  # taken before the tombstone: laid now
    assert stone.is_file()
    stone.write_text("something else\n")
    with pytest.raises(rig_home.RigIdError, match="exists"):
        rig_home.adopt_id(BOARD, "rig-1")


@pytest.mark.no_rig
def test_a_failed_adoption_leaves_no_tombstone(orca_home, monkeypatch):
    filed_by_usb_serial(orca_home)
    monkeypatch.setattr(rig_home, "rig_id", lambda *a: "elsewhere")
    with pytest.raises(rig_home.RigIdError, match="not found"):
        rig_home.adopt_id(BOARD, "rig-1")
    assert not (orca_home / "rigs" / "rig-1").exists() and not list((orca_home / "rigs").glob(".*"))
