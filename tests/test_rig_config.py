"""The camera rig's config.yaml / calibration.yaml (orca_core.rig_config)."""

import shutil

import pytest
import yaml

from orca_core.rig_config import RigConfig, RigConfigError, get_rig_path


@pytest.fixture
def rig_copy(tmp_path):
    path = tmp_path / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("local.yaml"))
    return path


def _edit(path, change, name="config.yaml"):
    config = yaml.safe_load((path / name).read_text())
    change(config)
    (path / name).write_text(yaml.safe_dump(config))


def _turntable(path, change):
    _edit(path, change, "turntable.yaml")


def test_packaged_rig_loads():
    rig = RigConfig.load()
    assert (rig.version, rig.name) == ("v1", "camera-rig")
    assert rig.hard_stop.arm_sector == (125.0, 145.0)
    assert rig.travel == rig.hard_stop.travel == 320.0
    assert rig.stops.angles[0] == 0.0 and rig.stops.angles[-1] == 315.0


def test_wider_fin_costs_travel(rig_copy):
    _turntable(rig_copy, lambda c: c["hard_stop"]["fin"].update(fin_angle=25.0))
    with pytest.raises(RigConfigError, match="travel 320.0° does not match the hard stop's 315.0°"):
        RigConfig.load(path=str(rig_copy))


def test_fin_contact_must_meet_the_arm(rig_copy):
    _turntable(rig_copy, lambda c: c["hard_stop"]["fin"].update(fin_contact_angle=140.0))
    with pytest.raises(RigConfigError, match="must meet the arm's edge at 145.0°"):
        RigConfig.load(path=str(rig_copy))


def test_stops_stay_inside_the_travel(rig_copy):
    _turntable(rig_copy, lambda c: c["stops"].update(count=23))
    with pytest.raises(RigConfigError, match="leave the travel"):
        RigConfig.load(path=str(rig_copy))


def test_search_needs_one_sigma_per_direction(rig_copy):
    _edit(rig_copy, lambda c: c["solver"]["search"]["tower"]["tilt"].update(sigma=[0.3]))
    with pytest.raises(RigConfigError, match="solver.search.tower.tilt"):
        RigConfig.load(path=str(rig_copy))


def test_unknown_stop_key_is_reported(rig_copy):
    _turntable(rig_copy, lambda c: c["stops"].update(steps=15))
    with pytest.raises(RigConfigError, match="malformed"):
        RigConfig.load(path=str(rig_copy))


def test_save_calibration_keeps_history(rig_copy):
    rig = RigConfig.load(path=str(rig_copy))
    assert rig.load_calibration().get("history", []) == []    # calibration.yaml is per rig, not shipped
    first = dict(rig.load_calibration(), calibrated_at="2026-11-06T12:00:00", axis={"tilt": [0.1, 0.0], "offset": [0.2, 0.0]})
    rig.save_calibration(first)
    assert rig.load_calibration()["history"] == []          # the empty template is not a run
    rig.save_calibration(dict(first, calibrated_at="2026-11-07T12:00:00"))
    saved = rig.load_calibration()
    assert saved["calibrated_at"] == "2026-11-07T12:00:00"
    assert [h["calibrated_at"] for h in saved["history"]] == ["2026-11-06T12:00:00"]
    assert saved["history"][0]["axis"]["tilt"] == [0.1, 0.0]


def test_two_cameras_and_the_twelve_tile_tower():
    rig = RigConfig.load()
    assert list(rig.cameras) == ["a", "b"] and rig.active_cameras == ["a", "b"]
    assert rig.raw["camera"] is rig.raw["cameras"]["a"]
    assert rig.camera_azimuth("a") == 0.0 and abs(rig.camera_azimuth("b") - 90.0) < 1e-6
    b = rig.nominal_of("b")
    assert abs(b["position"][1] - 224.1) < 1e-6 and abs(b["look_at"][2] - (475.1 - 224.1)) < 1e-6   # 45° down
    assert len(rig.raw["calibration_object"]["tiles"]) == 12


def test_unplugged_camera_and_old_single_camera_config(rig_copy):
    _edit(rig_copy, lambda c: c["cameras"]["b"].update(enabled=False))
    assert RigConfig.load(path=str(rig_copy)).active_cameras == ["a"]

    def single(c):
        c["camera"] = c.pop("cameras")["a"]
        c["tower"] = "v1"
    _edit(rig_copy, single)
    old = RigConfig.load(path=str(rig_copy))
    assert list(old.cameras) == ["a"] and len(old.raw["calibration_object"]["tiles"]) == 8


def test_camera_needs_a_mount_hole_and_an_a(rig_copy):
    _edit(rig_copy, lambda c: c["cameras"]["a"]["mount"].update(distance=265.0))
    with pytest.raises(RigConfigError, match="cameras.a.mount.distance 265 is not a hole"):
        RigConfig.load(path=str(rig_copy))
    _edit(rig_copy, lambda c: c["cameras"].update(c1=c["cameras"].pop("a")))
    with pytest.raises(RigConfigError, match="camera 'a' is missing"):
        RigConfig.load(path=str(rig_copy))


def test_unknown_tower_is_reported(rig_copy):
    _edit(rig_copy, lambda c: c.update(tower="v9"))
    with pytest.raises(RigConfigError, match="tower 'v9'"):
        RigConfig.load(path=str(rig_copy))


def test_local_yaml_holds_this_rigs_own_values(rig_copy):
    rig = RigConfig.load(path=str(rig_copy))
    assert rig.cameras["b"]["uvc"]["device"]["serial"] is None
    rig.save_local({"cameras": {"b": {"uvc": {"device": {"serial": "BBB"}, "absolute_focus": 20}}}})
    r = RigConfig.load(path=str(rig_copy))
    assert r.cameras["b"]["uvc"]["device"]["serial"] == "BBB" and r.cameras["b"]["uvc"]["absolute_focus"] == 20
    assert r.cameras["b"]["uvc"]["device"]["vendor"] == 1133                # merged, not replaced
    assert yaml.safe_load((rig_copy / "config.yaml").read_text())["cameras"]["b"]["uvc"]["device"]["serial"] is None
