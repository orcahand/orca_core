"""The bad photo left out of a pose's solve, not the pose (estimate.StudyFit.solve): per-camera mask
limits, re-solves without the bad views, at least two good views per camera."""
import pytest
import yaml

from visual_calibration.rig_config import RigConfig, RigConfigError


class Fit:
    """estimate.StudyFit with a stand-in solve: a view's quality from `masks` {(angle, camera): mask_only}
    (0.05 when not named; `after`: the masks of each later solve in turn, the last one for the rest;
    `fingers`: finger_missed of the views named, 0 for the rest). The rig's calibration has cameras a, b."""

    def __init__(self, masks, after=None, hs=None, fingers=None):
        from hand_study import estimate
        self.f = estimate.StudyFit.__new__(estimate.StudyFit)
        self.f.usable = lambda frames: frames
        self.f.cameras = {"a": None, "b": None}
        self.fingers = fingers or {}
        self.f.rig = type("Rig", (), {"hand_study": {**estimate.HAND_STUDY_DEFAULTS, **(hs or {})}})()
        self.masks, self.after, self.calls = masks, after, []
        self.f.solve_views = self.solve_views

    def solve_views(self, frames, q0, mount, rounds=2, split=True, edge_need=None):
        from hand_study import estimate
        masks = self.after[min(len(self.calls), len(self.after)) - 1] if self.after and self.calls else self.masks
        self.calls.append([(f[0], f[2] if len(f) > 2 else "a") for f in frames])
        quality = [{"angle": f[0], **({"camera": f[2]} if len(f) > 2 else {}), "model_only": 0.0,
                    "finger_missed": self.fingers.get((f[0], f[2] if len(f) > 2 else "a"), 0.0),
                    "mask_only": masks.get((f[0], f[2] if len(f) > 2 else "a"), 0.05)} for f in frames]
        return {"joints": {}, "rms_px": 5.0, "quality": quality,
                "suspect": estimate.suspect(quality, estimate.mask_limits(self.f.rig.hand_study))}


FRAMES = [(a, None) for a in (45.0, 112.5, 180.0)] + [(a, None, "b") for a in (45.0, 112.5, 180.0)]


def test_a_bad_photo_is_left_out_and_the_pose_solved_again_without_it():
    fit = Fit({(112.5, "b"): 0.24})                         # camera B's limit is 0.20, A's 0.15
    out = fit.f.solve(FRAMES, {}, None)
    assert not out["suspect"] and out["solves"] == 2 and out["n_views_all"] == 6
    assert [(d["angle"], d.get("camera"), d["kind"]) for d in out["dropped_views"]] == [(112.5, "b", "mask_only")]
    assert (112.5, "b") not in fit.calls[1] and len(fit.calls[1]) == 5
    ok = Fit({(112.5, "b"): 0.18}).f.solve(FRAMES, {}, None)      # under B's own limit: kept
    assert ok["solves"] == 1 and not ok["dropped_views"] and not ok["suspect"]
    a = Fit({(112.5, "a"): 0.18}).f.solve(FRAMES, {}, None)       # over A's
    assert a["solves"] == 2 and [d["angle"] for d in a["dropped_views"]] == [112.5]


def test_a_view_bad_only_at_the_new_solution_goes_too_and_still_bad_after_that_the_pose_is_suspect():
    fit = Fit({(45.0, "a"): 0.4}, after=[{(180.0, "b"): 0.3}, {}])
    out = fit.f.solve(FRAMES, {}, None)
    assert out["solves"] == 3 and [d["angle"] for d in out["dropped_views"]] == [45.0, 180.0] and not out["suspect"]
    assert len(fit.calls[2]) == 4
    fit = Fit({(45.0, "a"): 0.4}, after=[{(180.0, "b"): 0.3}, {(112.5, "a"): 0.3}])
    out = fit.f.solve(FRAMES, {}, None)
    assert out["solves"] == 3 and out["suspect"][0]["view"] == "112°", "still a bad view after the last pass: suspect"


def test_a_pose_keeps_at_least_two_good_views_per_camera_or_is_suspect():
    out = Fit({(45.0, "b"): 0.5, (112.5, "b"): 0.5}).f.solve(FRAMES, {}, None)
    assert out["solves"] == 1 and out["suspect"][-1]["kind"] == "few_views"
    assert "camera b 1" in out["suspect"][-1]["text"] and len(out["dropped_views"]) == 2
    from hand_study import estimate
    out = Fit({(45.0, "b"): 0.5}, hs={"min_views_per_camera": 3}).f.solve(FRAMES, {}, None)
    assert out["suspect"][-1]["kind"] == "few_views"
    old, estimate.DROP_VIEWS = estimate.DROP_VIEWS, False
    try:
        out = Fit({(112.5, "b"): 0.24}).f.solve(FRAMES, {}, None)
        assert out["suspect"] and "dropped_views" not in out, "STUDY_DROP_VIEWS=0: the pose as before"
    finally:
        estimate.DROP_VIEWS = old


def test_a_view_missing_the_fingers_is_not_left_out_its_pose_is_suspect():
    """finger_missed says the solve is wrong, not the photo: dropping that view would hide it."""
    fit = Fit({}, fingers={(112.5, "b"): 0.4})
    out = fit.f.solve(FRAMES, {}, None)
    assert out["solves"] == 1 and not out["dropped_views"] and len(fit.calls) == 1
    assert [w["kind"] for w in out["suspect"]] == ["finger_missed"]
    both = Fit({(45.0, "a"): 0.3}, after=[{}], fingers={(112.5, "b"): 0.4}).f.solve(FRAMES, {}, None)
    assert [d["kind"] for d in both["dropped_views"]] == ["mask_only"] and both["suspect"][0]["kind"] == "finger_missed"


def test_too_few_views_of_a_camera_make_the_pose_suspect_before_any_view_is_dropped():
    """Checked against the rig's cameras first, not only once a bad view is found."""
    one_b = FRAMES[:3] + FRAMES[3:4]
    fit = Fit({})
    out = fit.f.solve(one_b, {}, None)
    assert out["solves"] == 1 and out["suspect"][-1]["kind"] == "few_views" and "camera b 1" in out["suspect"][-1]["text"]
    out = Fit({}).f.solve(FRAMES[:3], {}, None)                       # camera b took no photo at all
    assert out["suspect"][-1]["kind"] == "few_views" and out["suspect"][-1]["views"] == {"a": 3, "b": 0}
    assert not Fit({}).f.solve(FRAMES, {}, None)["suspect"]


def test_the_mask_limits_are_the_rig_s_per_camera():
    hs = RigConfig.load().hand_study
    from hand_study import estimate
    assert estimate.mask_limits(hs) == {"*": 0.15, "b": 0.20}
    assert estimate.limit_of(estimate.mask_limits(hs), "c") == 0.15 and estimate.limit_of(0.3, "b") == 0.3


@pytest.mark.parametrize("bad", [{"mask_only_max_camera": {"b": 1.5}}, {"mask_only_max_camera": [0.2]},
                                 {"min_views_per_camera": 0}, {"min_views_per_camera": 2.5}])
def test_the_mask_settings_are_checked(tmp_path, bad):
    import shutil
    from visual_calibration.rig_config import get_rig_path
    path = tmp_path / "rig"
    shutil.copytree(get_rig_path(), path)
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    cfg["hand_study"].update(bad)
    (path / "config.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(RigConfigError, match=f"hand_study.{next(iter(bad))}"):
        RigConfig.load(path=str(path))
