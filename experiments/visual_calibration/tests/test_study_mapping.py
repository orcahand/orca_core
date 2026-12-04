"""hand_study.mapping: orca_core's linear map from an archived run, its ratios from orca_core."""

import math

import pytest
import yaml
from orca_core.hand_config import OrcaHandConfig

from hand_study.mapping import HAND_MAP, LinearMap, hand_map

MODEL = "orcahand-right"


def _info(folder="/x/hands/ser-0001", source="model", roms=None):
    """orca-ui's /api/hand/info for a right hand: the packaged map, with `roms` in force."""
    c = OrcaHandConfig.from_config_path(model_name=MODEL)
    return {"model_name": MODEL,
            "hand": {"id": "ser-0001", "folder": folder, "joint_ranges": {"source": source}},
            "joints": [{"id": j, "motor_id": c.joint_to_motor_map[j], "inverted": c.joint_inversion_dict[j],
                        "rom": (roms or {}).get(j, c.joint_roms_dict[j])} for j in c.joint_ids]}


def _limits():
    return {m: [0.1 * m, 0.1 * m + 3.0] for m in range(1, 18)}


def _archive(path, roms=None, **extra):
    path.mkdir(parents=True, exist_ok=True)
    (path / "calibration.yaml").write_text(yaml.safe_dump({"schema": 1, "motor_limits": _limits(), **extra}))
    if roms:
        (path / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": roms}))
    (path / HAND_MAP).write_text(yaml.safe_dump(hand_map(_info(source="measured" if roms else "model", roms=roms))))
    return path


def test_hand_map_from_orca_ui():
    m = hand_map(_info(source="measured"))
    assert m["hand"] == "ser-0001" and m["model"] == MODEL and m["joint_ranges"] == "measured"
    assert m["joints"]["ring_mcp"]["motor"] == 7 and m["joints"]["ring_mcp"]["inverted"] is True


def test_ratios_come_from_orca_core_and_follow_the_measured_ranges(tmp_path):
    """orca_core 0.14 stores no ratios: the motor's travel over the range in force."""
    L = LinearMap(_archive(tmp_path / "a"))
    lo, hi = L.rom["index_mcp"]
    assert L.ratio[3] == pytest.approx(3.0 / (hi - lo))
    assert L.to_joint("index_mcp", 0.3) == pytest.approx(lo) and L.to_joint("index_mcp", 3.3) == pytest.approx(hi)
    assert L.to_joint("ring_mcp", 0.7) == pytest.approx(L.rom["ring_mcp"][1])    # inverted: the lower limit is the top
    assert L.to_motor("index_mcp", L.to_joint("index_mcp", 2.2)) == pytest.approx(2.2)
    M = LinearMap(_archive(tmp_path / "b", roms={"index_mcp": [-10.0, 90.0]}))
    assert M.rom["index_mcp"] == (-10.0, 90.0) and M.ratio[3] == pytest.approx(3.0 / 100.0)
    assert M.to_joint("index_mcp", 3.3) == pytest.approx(90.0) and M.ratio[7] == pytest.approx(L.ratio[7])


def test_an_archive_orca_core_would_map_otherwise_is_refused(tmp_path):
    d = _archive(tmp_path / "a")
    m = yaml.safe_load((d / HAND_MAP).read_text())
    m["joints"]["index_mcp"]["inverted"] = True
    (d / HAND_MAP).write_text(yaml.safe_dump(m))
    with pytest.raises(ValueError, match="index_mcp"):
        LinearMap(d)


def test_ranges_held_on_the_board_are_the_frame(tmp_path):
    """A hand with no joint_ranges.yaml whose board holds ranges (section 16): orca-ui reports them in
    force, the archive records them, and both the run's map and the hand's own map use them."""
    import numpy as np
    from orca_core import board_store, hand_store
    from orca_core.board_store import BoardIdentity
    from orca_core.hardware_hand import MockOrcaHand
    from hand_study.mapping import stored_ranges
    folder, limits = _stored_hand("ser-0001")
    held = {"measured_at": "2026-11-20T10:00:00Z", "source": "camera rig", "joint_roms": {"index_mcp": [-12.5, 91.25]}}
    (folder / hand_store.BOARD_STORE_FILE).write_bytes(board_store.pack(
        yaml.safe_load((folder / "calibration.yaml").read_text()),
        identity=BoardIdentity(side="right", serial="ser-0001"), joint_ranges=held))
    hand = MockOrcaHand(model_name=MODEL)
    hand._use_stored_hand("ser-0001")
    hand._wrap_offsets_dict = {}
    assert hand.joint_ranges_info["stored_on"] == "board"
    assert stored_ranges(folder, MODEL) == {"index_mcp": [-12.5, 91.25]}
    c = hand.config                                          # what orca-ui's /api/hand/info reports
    info = {"model_name": MODEL, "hand": {"id": "ser-0001", "folder": str(folder), "joint_ranges": {"source": "measured"}},
            "joints": [{"id": j, "motor_id": c.joint_to_motor_map[j], "inverted": c.joint_inversion_dict[j],
                        "rom": list(c.joint_roms_dict[j])} for j in c.joint_ids]}
    run = tmp_path / "calib_q1"
    run.mkdir()
    (run / "calibration.yaml").write_text((folder / "calibration.yaml").read_text())
    (run / HAND_MAP).write_text(yaml.safe_dump(hand_map(info)))
    ids = c.motor_ids
    pos = np.array([limits[m][0] + 0.7 * (limits[m][1] - limits[m][0]) for m in ids])
    runtime = hand._motor_to_joint_pos(pos)
    for L in (LinearMap(run), LinearMap.of_hand(folder, MODEL)):
        assert L.rom["index_mcp"] == (-12.5, 91.25)
        mine = L.joints_of(ids, list(pos))
        assert max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9


def test_a_calibration_in_force_from_the_board_is_the_hand_s_map(tmp_path):
    """A hand whose calibration is in force only from its board (nothing copied to this computer):
    the hand's own map is the board's, as orca_core puts it in force."""
    import numpy as np
    from orca_core import board_store, hand_store
    from orca_core.board_store import BoardIdentity
    from orca_core.hardware_hand import MockOrcaHand
    from hand_study.mapping import stored_in_force
    folder, limits = _stored_hand("ser-0002")
    doc = yaml.safe_load((folder / "calibration.yaml").read_text())
    (folder / hand_store.BOARD_STORE_FILE).write_bytes(board_store.pack(
        doc, identity=BoardIdentity(side="right", serial="ser-0002")))
    (folder / "calibration.yaml").unlink()
    hand = MockOrcaHand(model_name=MODEL)
    hand._use_stored_hand("ser-0002")
    hand._wrap_offsets_dict = {}
    assert hand.calibration_info["stored_on"] == "board"
    assert stored_in_force(folder, MODEL)["motor"]["in_force"] == "board"
    ids = hand.config.motor_ids
    pos = np.array([limits[m][0] + 0.4 * (limits[m][1] - limits[m][0]) for m in ids])
    runtime = hand._motor_to_joint_pos(pos)
    mine = LinearMap.of_hand(folder, MODEL).joints_of(ids, list(pos))
    assert max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9


def test_an_old_archive_s_ratios_come_from_orca_core_too(tmp_path):
    """A run archived before 0.14 (full config.yaml): the ratios it stored are not read."""
    (tmp_path / "calibration.yaml").write_text(yaml.safe_dump({"motor_limits": {3: [1.0, 4.0], 7: [-2.0, 0.5]},
                                                               "joint_to_motor_ratios": {3: 0.5, 7: 0.5}}))
    (tmp_path / "config.yaml").write_text(yaml.safe_dump({
        "joint_ids": ["index_mcp", "ring_mcp"], "joint_to_motor_map": {"index_mcp": 3, "ring_mcp": -7},
        "joint_roms": {"index_mcp": [-25, 100], "ring_mcp": [-20, 105]}}))
    L = LinearMap(tmp_path)
    assert L.ratio == pytest.approx({3: 3.0 / 125, 7: 2.5 / 125}) and L.inverted == {"index_mcp": False, "ring_mcp": True}
    assert L.to_joint("index_mcp", 1.0 + 0.024 * 10) == pytest.approx(-15.0)


def test_a_packaged_config_copy_is_refused_clearly(tmp_path):
    """A 0.14 packaged config.yaml has no joint_roms (they come from shared.yaml)."""
    (tmp_path / "calibration.yaml").write_text(yaml.safe_dump({"motor_limits": _limits()}))
    (tmp_path / "config.yaml").write_text(yaml.safe_dump({"joint_ids": ["index_mcp"],
                                                          "joint_to_motor_map": {"index_mcp": 3}}))
    with pytest.raises(ValueError, match="hand_map.yaml"):
        LinearMap(tmp_path)


def test_unwrap_takes_a_turn_off():
    L = LinearMap.__new__(LinearMap)
    L.limits, L.motor = {3: (1.0, 4.0)}, {"index_mcp": 3}
    assert L.unwrap("index_mcp", 1.0 + 2 * math.pi) == pytest.approx(1.0)


def test_night_archives_the_hand_folder_and_checks_it(tmp_path, monkeypatch):
    """calibrate/snapshot on orca_core 0.14: the files come from the folder orca-ui names."""
    from hand_study import night
    folder = _archive(tmp_path / "hands" / "ser-0001", roms={"index_mcp": [-10.0, 90.0]})
    (folder / HAND_MAP).unlink()
    info = _info(folder=str(folder), source="measured", roms={"index_mcp": [-10.0, 90.0]})
    L = LinearMap.of_hand(folder, MODEL)
    motors = {"motors": [{"id": m, "position": 0.1 * m + 1.5} for m in range(1, 18)]}
    replies = {"/hand/info": info, "/status": {"state": "connected", "hardware_version": None}, "/motors/direct": motors}
    monkeypatch.setattr(night, "call", lambda path, *a, **k: replies[path])
    live = L.joints_of(list(range(1, 18)), [0.1 * m + 1.5 for m in range(1, 18)])
    assert live["index_mcp"] == pytest.approx(40.0)
    monkeypatch.setattr(night, "Hand", lambda stream: type("H", (), {"estimate": lambda self: dict(live)})())
    n = night.Night.__new__(night.Night)
    n.stream = None
    out = tmp_path / "calib_x"
    n.archive_hand(out)
    assert {p.name for p in out.iterdir()} == {"calibration.yaml", "joint_ranges.yaml", HAND_MAP}
    assert yaml.safe_load((out / HAND_MAP).read_text())["hardware_version"] is None   # what orca-ui had in force
    n.check_archive(out)                                   # matches the live estimate
    live["index_mcp"] = 43.0
    with pytest.raises(night.Abort, match="live estimate") as e:
        n.check_archive(out)
    assert "reconnect" not in str(e.value)
    (folder / "joint_ranges.yaml").write_text(yaml.safe_dump({"schema": 1, "joint_roms": {"index_mcp": [-5.0, 85.0]}}))
    with pytest.raises(night.Abort, match="reconnect the hand"):   # new ranges on file, not in force yet
        n.check_archive(out)


def _stored_hand(hid, cal_extra=None, roms=None):
    """A right hand filed under `hid`, calibrated (fingerprint of the packaged map), `roms` measured."""
    from orca_core import hand_store
    from orca_core.calibration import joint_fingerprints
    f = hand_store.hand_dir(hid)
    f.mkdir(parents=True)
    (f / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": hid, "model": MODEL}))
    limits = {m: [-1.0 + 0.1 * m, 1.6 + 0.13 * m] for m in range(1, 18)}
    fingerprint = joint_fingerprints(OrcaHandConfig.from_config_path(model_name=MODEL))
    (f / "calibration.yaml").write_text(yaml.safe_dump({"schema": 1, "calibrated": True, "wrist_calibrated": True,
                                                        "motor_limits": limits, "fingerprint": fingerprint,
                                                        **(cal_extra or {})}))
    if roms:
        hand_store.write_joint_ranges(f, roms, source="test")
    return f, limits


@pytest.mark.parametrize("cal_extra, roms", [
    (None, None),
    (None, {"index_mcp": [-12.0, 95.0], "ring_pip": [0.0, 100.0]}),
    ({"joint_roms_measured": {"index_mcp": [-20.0, 80.0]}}, None),
    ({"joint_roms_measured": {"index_mcp": [-20.0, 80.0]}, "rom_frame": "centered"}, None),
    ({"fingerprint": {"index_mcp": "another mapping"}}, None),
], ids=["model", "measured ranges", "encoder span", "encoder span centered", "a joint's mapping changed"])
def test_the_map_is_orca_core_s_own(cal_extra, roms):
    """LinearMap gives what the hand itself reads from the same motor positions (OrcaHand's map)."""
    import numpy as np
    from orca_core.hardware_hand import MockOrcaHand
    folder, limits = _stored_hand("ser-0001", cal_extra, roms)
    if cal_extra and "fingerprint" in cal_extra:            # a fingerprint for every joint, one of them changed
        doc = yaml.safe_load((folder / "calibration.yaml").read_text())
        from orca_core.calibration import joint_fingerprints
        doc["fingerprint"] = {**joint_fingerprints(OrcaHandConfig.from_config_path(model_name=MODEL)),
                              "index_mcp": "another mapping"}
        (folder / "calibration.yaml").write_text(yaml.safe_dump(doc))
    hand = MockOrcaHand(model_name=MODEL)
    hand._use_stored_hand("ser-0001")
    hand._wrap_offsets_dict = {}
    L = LinearMap.of_hand(folder, MODEL)
    ids = hand.config.motor_ids
    for t in (0.0, 0.3, 0.9):
        pos = np.array([limits[m][0] + t * (limits[m][1] - limits[m][0]) for m in ids])
        runtime = {j: v for j, v in hand._motor_to_joint_pos(pos).items() if v is not None}
        mine = L.joints_of(ids, list(pos))
        assert set(mine) == set(runtime)
        assert max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9


# --- the hardware version in force (a v2.1 left hand drives thumb_mcp/thumb_dip the other way) ---

LEFT = "orcahand-left"


def _v21_hand(hid, roms=None, version=210):
    """orca_core's own left hand of `version` as hand_factory puts it in force (the board's version),
    filed under `hid` and calibrated with the fingerprint of the map in force: (hand, limits)."""
    from orca_core import hand_store
    from orca_core.calibration import joint_fingerprints
    from orca_core.hardware_hand import MockOrcaHand
    hand = MockOrcaHand(model_name=LEFT)
    hand._board_hardware_version = version
    hand._apply_hardware_version()
    f = hand_store.hand_dir(hid)
    f.mkdir(parents=True)
    (f / "hand.yaml").write_text(yaml.safe_dump({"schema": 1, "id": hid, "model": LEFT}))
    limits = {m: [-1.0 + 0.1 * m, 1.6 + 0.13 * m] for m in range(1, 18)}
    (f / "calibration.yaml").write_text(yaml.safe_dump({"schema": 1, "calibrated": True, "wrist_calibrated": True,
                                                        "motor_limits": limits,
                                                        "fingerprint": joint_fingerprints(hand.config)}))
    if roms:
        hand_store.write_joint_ranges(f, roms, source="test")
    hand._use_stored_hand(hid)
    hand._wrap_offsets_dict = {}
    return hand, limits


def _info_of(hand, hid):
    """orca-ui's /api/hand/info of the connected `hand` (service.py: its config in force)."""
    c = hand.config
    from orca_core import hand_store
    return {"model_name": LEFT, "hand": {"id": hid, "folder": str(hand_store.hand_dir(hid)),
                                         "joint_ranges": {"source": "measured" if c.measured_joint_roms_dict else "model"}},
            "joints": [{"id": j, "motor_id": c.joint_to_motor_map[j], "inverted": c.joint_inversion_dict[j],
                        "rom": list(c.joint_roms_dict[j])} for j in c.joint_ids]}


def _archive_of(run, hand, hid, status):
    from orca_core import hand_store
    run.mkdir(parents=True)
    (run / "calibration.yaml").write_text((hand_store.hand_dir(hid) / "calibration.yaml").read_text())
    (run / HAND_MAP).write_text(yaml.safe_dump(hand_map(_info_of(hand, hid), status)))
    return run


@pytest.mark.parametrize("status", [{"hardware_version": 210}, None], ids=["version recorded", "archived before"])
@pytest.mark.parametrize("roms", [None, {"thumb_mcp": [-15.0, 95.0], "index_mcp": [-12.0, 95.0]}],
                         ids=["model ranges", "measured ranges"])
def test_a_left_v21_hand_s_archive_is_mapped_as_the_hand_runs(tmp_path, status, roms):
    """hand-B (orcahand-left, v2.1): orca_core puts joint_to_motor_map_v21 in force, so thumb_mcp
    and thumb_dip run inverted. The archive is orca_core's map at that version, the one the hand reads."""
    import numpy as np
    hid = f"ser-01{len(roms or {})}{int(bool(status))}"
    hand, limits = _v21_hand(hid, roms)
    assert hand.config.is_v21 and hand.config.joint_inversion_dict["thumb_mcp"] and hand.config.joint_inversion_dict["thumb_dip"]
    run = _archive_of(tmp_path / "calib_q1", hand, hid, status)
    assert ("hardware_version" in yaml.safe_load((run / HAND_MAP).read_text())) == bool(status)
    L = LinearMap(run)
    assert L.inverted["thumb_mcp"] and L.inverted["thumb_dip"]
    assert all(L.calibrated(j) for j in L.joints)              # the v2.1 fingerprint holds: nothing dropped
    ids = hand.config.motor_ids
    for t in (0.0, 0.3, 0.9):
        pos = np.array([limits[m][0] + t * (limits[m][1] - limits[m][0]) for m in ids])
        runtime = hand._motor_to_joint_pos(pos)
        mine = L.joints_of(ids, list(pos))
        assert set(mine) == set(runtime) and max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9
    from hand_study.mapping import measured_in_force
    assert measured_in_force(yaml.safe_load((run / HAND_MAP).read_text())) == (roms or {})
    from orca_core import hand_store
    H = LinearMap.of_hand(hand_store.hand_dir(hid), LEFT, 210)
    assert (H.motor, H.inverted, H.rom, H.limits, H.ratio) == (L.motor, L.inverted, L.rom, L.limits, L.ratio)


@pytest.mark.parametrize("status", [{"hardware_version": 2}, {"hardware_version": None}, None],
                         ids=["v2.0 recorded", "unknown recorded", "archived before"])
def test_a_left_hand_on_the_base_map_is_mapped_as_before(tmp_path, status):
    """A left hand orca_core runs at v2.0 (or no version): the base map, thumbs not inverted."""
    import numpy as np
    hand, limits = _v21_hand("ser-0030", version=200)
    assert not hand.config.joint_inversion_dict["thumb_mcp"]
    L = LinearMap(_archive_of(tmp_path / "a", hand, "ser-0030", status))
    assert not L.inverted["thumb_mcp"] and not L.inverted["thumb_dip"]
    pos = np.array([limits[m][0] + 0.6 * (limits[m][1] - limits[m][0]) for m in hand.config.motor_ids])
    runtime = hand._motor_to_joint_pos(pos)
    mine = L.joints_of(hand.config.motor_ids, list(pos))
    assert set(mine) == set(runtime) and max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9


def test_a_left_hand_mapped_otherwise_than_orca_core_s_version_is_still_refused(tmp_path):
    hand, _ = _v21_hand("ser-0020")
    run = _archive_of(tmp_path / "a", hand, "ser-0020", {"hardware_version": 210})
    m = yaml.safe_load((run / HAND_MAP).read_text())
    m["hardware_version"] = 200                                 # recorded v2.0: orca_core's base map, thumbs not inverted
    (run / HAND_MAP).write_text(yaml.safe_dump(m))
    with pytest.raises(ValueError, match=r"hardware version 200 maps thumb_(dip, thumb_mcp|mcp, thumb_dip) otherwise"):
        LinearMap(run)
    del m["hardware_version"]                                   # unrecorded: v2.1 matches, but one joint is off
    m["joints"]["index_mcp"]["inverted"] = not m["joints"]["index_mcp"]["inverted"]
    (run / HAND_MAP).write_text(yaml.safe_dump(m))
    with pytest.raises(ValueError, match=r"any hardware version maps index_mcp otherwise"):
        LinearMap(run)
    m["joints"]["index_mcp"]["inverted"] = not m["joints"]["index_mcp"]["inverted"]
    m["joints"]["thumb_dip"]["inverted"] = False                # only one thumb back: no version maps it so
    (run / HAND_MAP).write_text(yaml.safe_dump(m))
    with pytest.raises(ValueError, match=r"any hardware version maps thumb_(mcp|dip) otherwise"):
        LinearMap(run)


@pytest.mark.parametrize("status", [None, {"hardware_version": None}, {"hardware_version": 200},
                                    {"hardware_version": 210}, {"hardware_version": 211}],
                         ids=["archived before", "unknown", "v2.0", "v2.1", "v2.1.1"])
def test_a_right_hand_s_map_is_the_same_at_every_version(tmp_path, status):
    """No right model has a v2.1 map: its archive maps exactly as before, whatever the version."""
    ref = LinearMap(_archive(tmp_path / "ref", roms={"index_mcp": [-10.0, 90.0]}))
    run = _archive(tmp_path / "a", roms={"index_mcp": [-10.0, 90.0]})
    m = yaml.safe_load((run / HAND_MAP).read_text())
    m.update(status or {})
    (run / HAND_MAP).write_text(yaml.safe_dump(m))
    L = LinearMap(run)
    assert (L.joints, L.motor, L.inverted, L.rom, L.limits, L.ratio) == (ref.joints, ref.motor, ref.inverted,
                                                                       ref.rom, ref.limits, ref.ratio)
    from hand_study.mapping import measured_in_force
    assert measured_in_force(m) == {"index_mcp": [-10.0, 90.0]}


def test_hand_map_records_the_version_orca_ui_has_in_force():
    assert hand_map(_info(), {"hardware_version": 210})["hardware_version"] == 210
    assert "hardware_version" in hand_map(_info(), {"hardware_version": None})     # unknown is recorded too
    assert "hardware_version" not in hand_map(_info()) and "hardware_version" not in hand_map(_info(), {"state": "x"})


def test_v211_ranges_are_the_model_s_not_measured(tmp_path, monkeypatch):
    """A v2.1.1 hand takes joint_roms_v211 from the model: an archive of one reads them as the
    model's, recorded or not (the fewest ranges taken as measured), not as measured on the hand."""
    import dataclasses
    from orca_core.hand_config import OrcaHandConfig
    from hand_study.mapping import measured_in_force, ran_in_force
    original = OrcaHandConfig.from_config_path.__func__

    def with_v211(cls, *a, **k):
        return dataclasses.replace(original(cls, *a, **k), joint_roms_v211_dict={"wrist": [-40.0, 30.0]})
    monkeypatch.setattr(OrcaHandConfig, "from_config_path", classmethod(with_v211))
    hand, _ = _v21_hand("ser-0021", version=211)
    assert hand.config.joint_roms_dict["wrist"] == [-40.0, 30.0]
    run = _archive_of(tmp_path / "a", hand, "ser-0021", None)
    ran = yaml.safe_load((run / HAND_MAP).read_text())
    assert ran_in_force(ran)[0].hardware_version == 211 and measured_in_force(ran) == {}
    ran["hardware_version"] = 211
    assert measured_in_force(ran) == {}
    ran["hardware_version"] = 210                               # at v2.1.0 the same ranges were measured ones
    assert measured_in_force(ran) == {"wrist": [-40.0, 30.0]}
    import numpy as np
    L, ids = LinearMap(run), hand.config.motor_ids
    assert L.rom["wrist"] == (-40.0, 30.0)
    pos = np.array([-1.0 + 0.1 * m + 0.35 * (2.6 + 0.03 * m) for m in ids])
    runtime = hand._motor_to_joint_pos(pos)
    mine = L.joints_of(ids, list(pos))
    assert set(mine) == set(runtime) and max(abs(mine[j] - runtime[j]) for j in runtime) < 1e-9
