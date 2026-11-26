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


def test_hand_turns_with_the_found_mounting(uncalibrated, monkeypatch):
    """The hand sits on the tower's rods: found at 90°, the palm faces the camera at plate 180°."""
    from visual_calibration.overlay import hand_in_plate, plate_in_rig
    from orca_core.kinematics.transforms import Transform
    rig = uncalibrated
    monkeypatch.setattr(type(rig), "load_calibration", lambda self: {"mounting": {"yaw": 90.0, "side0_stop": 90.0}})
    cad = Transform.from_xyz_rpy([0, 0, 0], np.deg2rad(rig.raw["reference"]["hand_mount"]["rotation"])).rotation
    palm = cad.T @ [0.0, 1.0, 0.0]                                       # the CAD palm: plate +y on the CAD seat
    assert np.allclose((plate_in_rig(rig, 180.0) @ hand_in_plate(rig)).rotation @ palm, [1, 0, 0], atol=1e-6)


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
