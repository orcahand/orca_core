"""The live overlay: before calibration from the CAD, after it from calibration.yaml."""
import numpy as np

from visual_calibration.overlay import camera_model, overlay
from visual_calibration.rig_config import RigConfig


def test_nominal_overlay_shows_side_0_upright_at_its_stop(uncalibrated):
    rig = uncalibrated
    o = overlay(rig, rig.raw["calibration_object"]["side0_stop"])
    assert o["source"]["camera"] == "nominal"
    facing = {t["tile"]: np.array(t["outline"]) for t in o["tiles"] if t["facing"]}
    assert {"tile_r0_s0", "tile_r1_s0", "tile_r2_s0"} <= set(facing)
    w, h = o["lens"]["size"]
    for tile in ("tile_r1_s0", "tile_r2_s0"):                                   # row 0 tilts up, for camera b
        assert (facing[tile] > 0).all() and (facing[tile] < [w, h]).all()      # in the frame (90° mode)
    # the BRIO stands portrait, the rig's up along the raw image's +x: row 2 (the top) at larger raw x
    assert facing["tile_r2_s0"][:, 0].mean() > facing["tile_r0_s0"][:, 0].mean()


def test_calibrated_camera_replaces_the_cad(monkeypatch):
    rig = RigConfig.load()
    cal = {"lens": {"fx": 3000.0, "fy": 3000.0, "cx": 1920.0, "cy": 1080.0, "image_size": [3840, 2160],
                    "distortion": [0, 0, 0, 0, 0]},
           "camera": {"translation": [240.0, 0.0, 259.0], "rotation": [-90.0, 0.0, -90.0]}}
    monkeypatch.setattr(RigConfig, "load_calibration", lambda self: cal)
    lens, pose, source = camera_model(rig)
    assert source == {"lens": "calibrated", "camera": "calibrated"} and lens.fx == 3000.0
    assert np.allclose(pose.translation, [240.0, 0.0, 259.0])


def test_overlay_follows_the_found_mounting(monkeypatch):
    rig = RigConfig.load()
    monkeypatch.setattr(RigConfig, "load_calibration", lambda self: {"mounting": {"yaw": 180.0, "side0_stop": 0.0}})
    o = overlay(rig, 0.0)
    assert o["source"]["mounting"] == "photos"
    assert {"tile_r0_s0", "tile_r1_s0", "tile_r2_s0"} <= {t["tile"] for t in o["tiles"] if t["facing"]}


def test_the_hand_does_not_turn_with_the_found_mounting(uncalibrated, monkeypatch):
    """The tower's seat is its calibration session's only; the hand is always mounted the same
    way: found at 90° (before 1b), the palm still faces the camera at plate 270° as on the CAD seat."""
    from visual_calibration.overlay import hand_in_plate, plate_in_rig
    from orca_core.kinematics.transforms import Transform
    rig = uncalibrated
    cad = Transform.from_xyz_rpy([0, 0, 0], np.deg2rad(rig.raw["reference"]["hand_mount"]["rotation"])).rotation
    palm = cad.T @ [0.0, 1.0, 0.0]                                       # the CAD palm: plate +y on the CAD seat
    for cal in ({}, {"mounting": {"yaw": 90.0, "side0_stop": 90.0}}):
        monkeypatch.setattr(type(rig), "load_calibration", lambda self, cal=cal: cal)
        assert np.allclose((plate_in_rig(rig, 270.0) @ hand_in_plate(rig)).rotation @ palm, [1, 0, 0], atol=1e-6)


# The rig calibration (1b) of 26 Nov (tower on seat 0) and of 28 Nov 18:34 (tower seated turned 180°),
# as calibration.yaml has them (tower, mounting; the axis the same for both here).
CAL_26NOV = {"axis": {"tilt": [0.011, 0.12], "offset": [-0.006, 0.342]},
             "tower": {"tilt": [0.011, 0.12], "offset": [-0.006, 0.342], "yaw": 359.291, "yaw_from_mounting": -0.709},
             "mounting": {"yaw": 0.0, "measured": 359.4, "side0_stop": 180.0, "direction": 1, "snapped": True}}
CAL_28NOV = {"axis": CAL_26NOV["axis"],
             "tower": {"tilt": [0.011, 0.12], "offset": [-0.006, 0.342], "yaw": 179.743, "yaw_from_mounting": -0.257},
             "mounting": {"yaw": 180.0, "measured": 180.19, "side0_stop": 0.0, "direction": 1, "snapped": True}}


def _with(rig, monkeypatch, cal):
    monkeypatch.setattr(type(rig), "load_calibration", lambda self: cal)
    return rig


def _rz_deg(yaw):
    from visual_calibration.rig_calibration import _rz
    return _rz(np.array([yaw]))[0]


def test_a_calibration_on_seat_0_gives_the_hand_pose_it_always_did(uncalibrated, monkeypatch):
    """26 Nov style (mounting.yaw 0): the hand is Rz(tower.yaw) @ hand_mount, bit for bit, as
    before the seat was taken out; so is the tower (the overlay, the quick check)."""
    from orca_core.kinematics.transforms import Transform
    from visual_calibration.overlay import hand_in_plate, object_in_plate
    rig = _with(uncalibrated, monkeypatch, CAL_26NOV)
    m = rig.raw["reference"]["hand_mount"]
    before = Transform.from_rotation_translation(_rz_deg(359.291), np.zeros(3)) @ \
        Transform.from_xyz_rpy(m["translation"], np.deg2rad(m["rotation"]))
    assert np.array_equal(hand_in_plate(rig).matrix, before.matrix)
    assert np.array_equal(object_in_plate(rig).rotation, _rz_deg(359.291))
    # older files: no yaw_from_mounting, or no mounting at all -> tower.yaw as it stands
    for cal in ({**CAL_26NOV, "tower": {"yaw": 359.291}}, {"tower": {"yaw": 359.291}}):
        rig = _with(uncalibrated, monkeypatch, cal)
        assert np.array_equal(hand_in_plate(rig).matrix, before.matrix)
        assert np.array_equal(object_in_plate(rig).rotation, _rz_deg(359.291))


def test_the_hand_pose_is_the_same_whichever_seat_the_tower_was_calibrated_on(uncalibrated, monkeypatch):
    """The same connector (yaw_from_mounting), the tower on seat 0, 90, 180 or 270: one hand pose. The
    tower itself turns with its seat. 28 Nov's file (seat 180) gives the hand its 0.26° connector yaw,
    not 179.7°."""
    from visual_calibration.overlay import connector_yaw, hand_in_plate, object_in_plate, tower_seat
    hands, towers = [], []
    for seat in (0.0, 90.0, 180.0, 270.0):
        yaw = round((seat - 0.257) % 360.0, 3)
        cal = {**CAL_28NOV, "tower": {**CAL_28NOV["tower"], "yaw": yaw},
               "mounting": {**CAL_28NOV["mounting"], "yaw": seat}}
        rig = _with(uncalibrated, monkeypatch, cal)
        assert tower_seat(cal) == seat and abs(connector_yaw(cal) % 360.0 - 359.743) < 1e-9
        hands.append(hand_in_plate(rig).matrix)
        towers.append(object_in_plate(rig).rotation)
        assert np.allclose(towers[-1], _rz_deg(yaw), atol=1e-12)
    assert all(np.allclose(h, hands[0], atol=1e-9) for h in hands)
    assert not np.allclose(towers[0], towers[2], atol=1e-3)
    on_26 = hand_in_plate(_with(uncalibrated, monkeypatch, CAL_26NOV)).rotation
    on_28 = hand_in_plate(_with(uncalibrated, monkeypatch, CAL_28NOV)).rotation
    turn = np.degrees(np.arctan2((on_28 @ on_26.T)[1, 0], (on_28 @ on_26.T)[0, 0]))
    assert abs(turn - 0.452) < 1e-6                                     # the two connectors' yaws, not 180°


def test_the_tower_follows_the_seat_last_found_and_any_seat_asked_for(uncalibrated, monkeypatch):
    """A 1a applied after the 1b with the tower on another seat: the tower is drawn on the new seat
    (the connector from the 1b), the hand does not move."""
    from visual_calibration.overlay import hand_in_plate, object_in_plate
    rig = _with(uncalibrated, monkeypatch, CAL_28NOV)
    hand = hand_in_plate(rig).matrix
    assert np.allclose(object_in_plate(rig, 0.0).rotation, _rz_deg(-0.257), atol=1e-12)
    assert np.allclose(object_in_plate(rig, 90.0).rotation, _rz_deg(89.743), atol=1e-12)
    rig = _with(uncalibrated, monkeypatch, {**CAL_28NOV, "mounting": {**CAL_28NOV["mounting"], "yaw": 0.0, "side0_stop": 180.0}})
    assert np.allclose(object_in_plate(rig).rotation, _rz_deg(-0.257), atol=1e-12)
    assert np.array_equal(hand_in_plate(rig).matrix, hand)


def test_the_hand_patched_file_of_28_nov_reads_as_seat_0(uncalibrated, monkeypatch):
    """The live file patched by hand (tower.yaw -0.257, mounting.yaw 0; yaw_from_mounting and
    side0_stop left as solved): the same hand pose as the unpatched one."""
    from visual_calibration.overlay import hand_in_plate
    patched = {**CAL_28NOV, "tower": {**CAL_28NOV["tower"], "yaw": -0.257}, "mounting": {**CAL_28NOV["mounting"], "yaw": 0.0}}
    a = hand_in_plate(_with(uncalibrated, monkeypatch, patched)).matrix
    b = hand_in_plate(_with(uncalibrated, monkeypatch, CAL_28NOV)).matrix
    assert np.allclose(a, b, atol=1e-9)


def test_a_connector_off_square_turns_the_hand_and_an_edited_tower_yaw_counts(uncalibrated, monkeypatch):
    """The seat is the connector seat nearest the tower's turn: a turn that does not snap (a connector
    bolted 20° off square: the hand on its rods is turned too) stays in the hand, as before the seat
    was taken out; tower.yaw edited by hand is read as written, whatever yaw_from_mounting says."""
    from visual_calibration.overlay import hand_in_plate, object_in_plate
    off = {"tower": {"yaw": 20.5, "yaw_from_mounting": 0.5}, "mounting": {"yaw": 20.0, "snapped": False}}
    rig = _with(uncalibrated, monkeypatch, off)
    m = rig.raw["reference"]["hand_mount"]
    from orca_core.kinematics.transforms import Transform
    cad = Transform.from_xyz_rpy(m["translation"], np.deg2rad(m["rotation"]))
    assert np.array_equal(hand_in_plate(rig).matrix, (Transform.from_rotation_translation(_rz_deg(20.5), np.zeros(3)) @ cad).matrix)
    assert np.array_equal(object_in_plate(rig).rotation, _rz_deg(20.5))
    rig = _with(uncalibrated, monkeypatch, {"mounting": {"yaw": 20.0, "snapped": False}})        # before 1b
    assert np.allclose(hand_in_plate(rig).rotation, _rz_deg(20.0) @ cad.rotation, atol=1e-12)
    stale = {**CAL_26NOV, "tower": {**CAL_26NOV["tower"], "yaw": -0.257}}                     # yaw_from_mounting -0.709
    assert np.allclose(hand_in_plate(_with(uncalibrated, monkeypatch, stale)).rotation, _rz_deg(-0.257) @ cad.rotation, atol=1e-12)
    flipped = {**CAL_26NOV, "tower": {"yaw": 359.291}, "mounting": {"yaw": 180.0}}             # no yaw_from_mounting, a later 1a
    assert np.array_equal(hand_in_plate(_with(uncalibrated, monkeypatch, flipped)).rotation,
                          (Transform.from_rotation_translation(_rz_deg(359.291), np.zeros(3)) @ cad).rotation)
    assert np.allclose(object_in_plate(_with(uncalibrated, monkeypatch, flipped)).rotation, _rz_deg(179.291), atol=1e-12)


# The rig on 26 Nov, camera A at stop 0 (plate 0.088°): its 1a lens, and corners 0 and 15 of each tile
# it saw as detected in the real photo (session 20261126-164752-camera, stop_0000.00.png).
REAL_LENS = {"image_size": [3840, 2160], "fx": 2285.417, "fy": 2283.845, "cx": 1917.747, "cy": 1053.112,
             "distortion": [0.217012, -0.614472, 0.000275, 0.00208, 0.466576]}
REAL_CORNERS = {"tile_r0_s2": [[1412.024, 830.442], [934.79, 1261.464]],
                "tile_r1_s2": [[2182.523, 846.344], [1762.815, 1250.305]],
                "tile_r2_s2": [[3147.031, 810.35], [2620.681, 1287.553]]}


def test_nominal_camera_matches_a_real_photo(uncalibrated, monkeypatch):
    """Before 1b the overlay draws from camera A's mount, rolled as the BRIO stands (the rig's up
    is the raw +x): with the real 1a lens and the real holes (270/260/7) the tower's corners land
    within ~30 px of where the real photo has them; the roll the page's 90° turn used to pick put
    them ~1400 px off. The page's turn no longer matters: the pixels are the raw image's."""
    from visual_calibration.calibration_object import CalibrationObject
    from visual_calibration.overlay import object_in_plate, plate_in_rig
    rig = uncalibrated
    rig.raw["cameras"]["a"]["mount"].update(distance=270.0, height=260.0, tilt=7.0)
    monkeypatch.setattr(type(rig), "load_calibration", lambda self: {"lens": REAL_LENS, "mounting": {"yaw": 0.0}})
    lens, pose, source = camera_model(rig, "a")
    assert source == {"lens": "calibrated", "camera": "nominal"}
    obj = CalibrationObject.from_config(rig.raw["calibration_object"])
    to_cam = pose.inverse() @ plate_in_rig(rig, 0.088) @ object_in_plate(rig)
    err = [np.linalg.norm(lens.project(to_cam.apply_to_points(obj.tiles[t].pose.apply_to_points(obj.spec.corners[[0, 15]])))
                          - np.array(uv), axis=1) for t, uv in REAL_CORNERS.items()]
    assert np.median(np.concatenate(err)) < 60.0, err
