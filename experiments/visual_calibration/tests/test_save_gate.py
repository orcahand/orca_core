"""The rig calibration's save gate (visual_calibration.save_gate): its boundaries, as decided 26 Nov."""
import pytest

from visual_calibration.save_gate import camera_far_text, gate


def rotation(fit=0.9, a=(0.09, 0.04), b=(0.12, 0.09), photos=None, far=None) -> dict:
    """A 1b result as the solve writes it (std: camera a's at the top, b's under camera_b)."""
    out = {"fit": {"reprojection_px": fit},
           "std": {"camera_translation": [a[0], 0.01, -a[0]], "camera_rotation": [0.01, a[1], 0.0],
                   "axis_tilt": [5.0, 5.0],                     # not a camera's: never gated
                   "camera_b": {"translation": [b[0], 0.0, 0.0], "rotation": [0.0, 0.0, b[1]]}},
           "per_photo_px": photos or {"stop_0000.00": 0.9, "stop_0000.00_b": 1.1}}
    if far:
        out["camera_far"] = far
    return out


@pytest.mark.parametrize("fit, verdict", [(0.8, "ok"), (1.0, "ok"), (1.01, "warn"), (1.6, "warn"), (1.61, "block")])
def test_the_fit_warns_from_1_px_and_blocks_above_1_6_px(fit, verdict):
    g = gate(rotation(fit=fit), "rotation")
    assert g["verdict"] == verdict and g["fit_px"] == fit
    assert bool(g["blocks"]) == (verdict == "block") and bool(g["warnings"]) == (verdict == "warn")


@pytest.mark.parametrize("a, b, verdict", [((0.5, 0.2), (0.1, 0.1), "ok"), ((0.51, 0.1), (0.1, 0.1), "block"),
                                           ((0.1, 0.1), (0.1, 0.21), "block"), ((0.1, -0.25), (0.1, 0.1), "block")])
def test_a_camera_solved_worse_than_half_a_mm_or_a_fifth_of_a_degree_blocks(a, b, verdict):
    g = gate(rotation(a=a, b=b), "rotation")
    assert g["verdict"] == verdict
    assert g["precision"]["a"] == {"mm": abs(a[0]), "deg": abs(a[1])} and set(g["precision"]) == {"a", "b"}
    if verdict == "block":
        assert "camera" in g["blocks"][0] and "needs ±0.5 mm and ±0.2°" in g["blocks"][0]


def test_single_photos_never_block_and_those_over_3_px_are_listed_for_a_retake():
    g = gate(rotation(photos={"stop_0015.00": 2.9, "stop_0300.00_b": 6.2, "stop_0120.00": 3.4}), "rotation")
    assert g["verdict"] == "ok"
    assert g["retake"] == [{"photo": "stop_0300.00_b", "px": 6.2}, {"photo": "stop_0120.00", "px": 3.4}]


def test_a_camera_far_from_its_mount_is_a_warning_and_a_bad_fit_still_blocks():
    far = {"a": {"mm": 85.0, "deg": 6.5, "message": "..."}}
    g = gate(rotation(far=far), "rotation")
    assert g["verdict"] == "warn" and "camera a is 85 mm and 6.5° from where its mount puts it" in g["warnings"][0]
    assert gate(rotation(fit=2.0, far=far), "rotation")["verdict"] == "block"


def test_nothing_solved_or_no_precision_blocks_and_1a_is_gated_on_its_fit_only():
    assert gate(None, "rotation")["blocks"] == ["not solved yet"]
    assert gate({"fit": {"reprojection_px": 0.9}}, "rotation")["verdict"] == "block"
    nan = rotation()
    nan["std"]["camera_b"]["translation"] = [float("nan"), 0, 0]
    assert gate(nan, "rotation")["blocks"] == ["camera b's precision is unknown"]
    assert gate({"camera_fit": {"reprojection_px": 1.2}, "std": {}}, "camera")["verdict"] == "warn"
    assert gate({"camera_fit": {"reprojection_px": 1.7}}, "camera")["verdict"] == "block"


def test_a_camera_far_from_its_mount_is_told_to_set_it_in_rig_yaml_the_same_everywhere():
    """Review 26 Nov: the mount is the rig's own value (rig.yaml); both texts said config.yaml, and
    each worded it its own way."""
    from visual_calibration.checks import solve_warnings
    from visual_calibration.rig_config import RigConfig
    far = {"b": {"mm": 85.0, "deg": 6.5}}
    what, fix = camera_far_text("b", far["b"])
    assert "rig.yaml" in fix and "config.yaml" not in fix
    g = gate(rotation(far=far), "rotation")
    assert g["warnings"] == [f"{what}: {fix}"]
    w = next(w for w in solve_warnings(RigConfig.load(), "rotation", {"camera_far": far}, [])
             if w["code"] == "camera_far_from_config")
    assert w["message"].lower().startswith(what.lower()) and w["fix"].lower() == f"{fix}."


def test_the_gate_reads_the_solve_s_precision_once(monkeypatch):
    from visual_calibration import save_gate
    calls = []
    real = save_gate.precision
    monkeypatch.setattr(save_gate, "precision", lambda r: calls.append(1) or real(r))
    assert gate(rotation(), "rotation")["verdict"] == "ok" and len(calls) == 1
