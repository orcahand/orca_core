"""The turntable plate as don't-care in the hand study's masks (estimate.StudyFit): mask on the plate
that the model does not explain costs nothing in the fit and is not "not hand"; the hand's base in
front of the plate still counts. Without a known plate outline, the masks are scored as before."""
import numpy as np
import pytest

from visual_calibration import live_fit as lf
from visual_calibration.camera import Lens
from visual_calibration.rig_config import RigConfig

H, W = 120, 200
MODEL = (slice(40, 80), slice(100, 180))        # the hand model's silhouette (a box)
PLATE = (slice(30, 90), slice(10, 110))         # the plate's projection: overlaps the model's left end
FAR = (slice(45, 75), slice(20, 60))            # plate the segmenter took for hand, far from the model
NEAR = (slice(40, 80), slice(98, 100))          # hand's base just outside the model, on the plate (2 px)
CABLE = (slice(85, 100), slice(120, 170))       # a cable: not on the plate


def box(*boxes):
    m = np.zeros((H, W), bool)
    for b in boxes:
        m[b] = True
    return m


def fit_with(plate: bool):
    """A StudyFit with the model, the plate and the segmentation stubbed (one finger link)."""
    from hand_study import estimate
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    lab = box(MODEL).astype(np.uint8)
    f.label = lambda x, angle, lens, shape, offset=(0, 0), cam="a": lab.copy()
    f.plate = {"radius_mm": 110.0, "z_under_mm": -6.0} if plate else None
    f.plate_px = lambda angle, lens, shape, offset=(0, 0), cam="a": box(PLATE) if f.plate else None
    f.ids, f.cloud, f.x, f.lens_s = {"index_dp": 1}, {"index_dp": None}, np.zeros(6), None
    return f


def view_of(fg: np.ndarray, edges: np.ndarray | None = None) -> lf.View:
    fg = fg.astype(np.uint8)
    e = fg if edges is None else edges.astype(np.uint8)
    fy, fx = np.nonzero(fg)
    ey, ex = np.nonzero(e)
    return lf.View(90.0, np.array([0, 0]), fg, e, np.zeros(fg.shape, np.float32),
                   lf._even(np.c_[fx, fy], lf.N_FG), lf._even(np.c_[ex, ey], lf.N_EDGE), "b")


def inside(px: np.ndarray, b) -> int:
    return int(box(b)[px[:, 1], px[:, 0]].sum())


def test_mask_on_the_plate_the_model_does_not_explain_leaves_the_fit_s_samples():
    f = fit_with(plate=True)
    v = f._plate_dont_care(view_of(box(MODEL, FAR, NEAR, CABLE)), None)
    assert inside(v.fg_px, FAR) == 0 and inside(v.edge_px, FAR) == 0, "the plate far from the model: no cost"
    assert inside(v.fg_px, NEAR) > 0, "the hand's base just outside the model still pulls (PLATE_PAD_PX)"
    assert inside(v.fg_px, CABLE) > 0, "off the plate the mask counts as before"
    assert inside(v.fg_px, MODEL) > 0
    assert v.fg.sum() == box(MODEL, FAR, NEAR, CABLE).sum(), "fg (and to_fg) stay whole"
    # the fit's mask-cover residual: nothing from the plate pixels
    lab = box(MODEL).astype(np.uint8)
    r = lf.LiveHandFit._terms(f, np.zeros((0, 2)), lab, v)
    cover = r[:lf.N_FG][:len(v.fg_px)]
    assert cover.max() <= lf.CAP_PX and cover[box(CABLE)[v.fg_px[:, 1], v.fg_px[:, 0]]].min() > 0
    on_far_before = view_of(box(MODEL, FAR, NEAR, CABLE))
    before = lf.LiveHandFit._terms(f, np.zeros((0, 2)), lab, on_far_before)[:lf.N_FG]
    assert (r[:lf.N_FG] ** 2).sum() < (before ** 2).sum()


def test_without_a_plate_outline_the_view_is_as_it_came():
    f = fit_with(plate=False)
    v0 = view_of(box(MODEL, FAR, CABLE))
    v = f._plate_dont_care(v0, None)
    assert v is v0 and v.plate is None and inside(v.fg_px, FAR) > 0


def test_the_plate_is_not_counted_as_not_hand_but_reported():
    fg = box(MODEL, FAR, CABLE)
    n_model, n_far, n_cable = box(MODEL).sum(), box(FAR).sum(), box(CABLE).sum()
    with_plate = fit_with(plate=True)
    q = with_plate.quality([with_plate._plate_dont_care(view_of(fg), None)])[0]
    assert q["mask_only"] == round(n_cable / (n_model + n_cable), 3)
    assert q["plate"] == round(n_far / fg.sum(), 3)
    without = fit_with(plate=False)
    q0 = without.quality([without._plate_dont_care(view_of(fg), None)])[0]
    assert q0["mask_only"] == round((n_far + n_cable) / fg.sum(), 3) and "plate" not in q0, "today's behaviour"


def test_the_hint_names_the_plate():
    from hand_study import estimate
    why = estimate.suspect([{"angle": 46.0, "camera": "b", "mask_only": 0.3, "finger_missed": 0.0}])
    assert why[0]["text"] == "46° (camera b): 30% of the mask not hand (rods, cables, the plate, shadow?)"


class _Rig:
    def __init__(self, plate):
        self.raw = {"plate": plate} if plate is not None else {}


def test_the_plate_outline_comes_from_the_rig_config():
    from hand_study import estimate
    assert estimate.plate_outline(RigConfig.load()) == {"radius_mm": 110.0, "z_under_mm": -6.0}, "rev7 on v1 rigs"
    for p in (None, {}, {"model": "none"}, {"model": "none", "outline": {"rev7": {"radius_mm": 110}}},
              {"model": "auto", "outline": {"rev7": {"radius_mm": 110}}}):
        assert estimate.plate_outline(_Rig(p)) is None, f"no plate: masks as before ({p})"
    assert estimate.plate_outline(_Rig({"model": "x", "outline": {"x": {"radius_mm": 90}}})) == \
        {"radius_mm": 90.0, "z_under_mm": 0.0}
    for bad in ({"radius": 110}, {"radius_mm": 0}, {"radius_mm": 110, "z_under_mm": 3}, 110):
        with pytest.raises(ValueError, match="plate.outline.x"):
            estimate.plate_outline(_Rig({"model": "x", "outline": {"x": bad}}))


def test_the_rev9_plate_has_its_outline():
    """rev9 (2 Dec): the flat 6 mm disc, r 125, top face z 0; the shared default stays rev7."""
    from hand_study import estimate
    rig = RigConfig.load()
    assert rig.raw["plate"]["model"] == "rev7"
    assert rig.raw["plate"]["outline"]["rev9"] == {"radius_mm": 125.0, "z_under_mm": -6.0}
    rig.raw["plate"] = {**rig.raw["plate"], "model": "rev9"}
    assert estimate.plate_outline(rig) == rig.plate_outline == {"radius_mm": 125.0, "z_under_mm": -6.0}


def _rig_with(tmp_path, rig_yaml: str) -> str:
    import shutil
    from visual_calibration.rig_config import get_rig_path
    shutil.copytree(get_rig_path(), tmp_path / "rig")
    (tmp_path / "rig" / "rig.yaml").write_text(rig_yaml)
    return str(tmp_path / "rig")


def test_a_rig_yaml_that_names_rev9_gets_its_outline(tmp_path):
    from hand_study import estimate
    rig = RigConfig.load(path=_rig_with(tmp_path, "plate:\n  model: rev9\n"))
    assert estimate.plate_outline(rig) == {"radius_mm": 125.0, "z_under_mm": -6.0}


def test_a_plate_model_without_an_outline_fails_loudly(tmp_path):
    """Not None (masks scored as if there were no plate, the frame-edge drop counting it): an error
    naming the model, from plate_outline and already when the rig loads."""
    from hand_study import estimate
    from visual_calibration.rig_config import RigConfigError
    for p in ({"model": "rev10", "outline": {"rev7": {"radius_mm": 110}}}, {"model": "rev7"},
              {"outline": {"rev7": {"radius_mm": 110}}},
              {"model": None, "outline": {"rev7": {"radius_mm": 110}}}):
        with pytest.raises(RigConfigError, match=r"plate\.model .* has no outline"):
            estimate.plate_outline(_Rig(p))
    with pytest.raises(RigConfigError, match=r"plate\.model 'rev10' has no outline: config.yaml plate.outline has rev7, rev9"):
        RigConfig.load(path=_rig_with(tmp_path, "plate:\n  model: rev10\n"))


def test_a_rig_can_say_it_has_no_known_plate(tmp_path):
    from hand_study import estimate
    assert estimate.plate_outline(RigConfig.load(path=_rig_with(tmp_path, "plate:\n  model: none\n"))) is None


def test_the_plate_projects_where_it_is():
    """A camera 400 mm straight above the axis: the plate is a disc of f r / 400 px round the centre,
    its 6 mm rim hidden under it."""
    from hand_study import estimate
    from orca_core.kinematics.transforms import Transform
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.plate = {"radius_mm": 110.0, "z_under_mm": -6.0}
    f.cam = Transform.from_rotation_translation(np.diag([1.0, -1.0, -1.0]), np.array([0.0, 0.0, 400.0]))
    f.cameras, f.lens, f.rig = {}, None, None
    lens = Lens(400.0, 400.0, 200.0, 150.0, (400, 300))
    f.lens_of = lambda cam, l: l
    old = estimate.plate_in_rig
    estimate.plate_in_rig = lambda rig, angle: Transform.identity()
    try:
        m = f.plate_px(0.0, lens, (300, 400))
        crop = f.plate_px(0.0, lens, (100, 100), offset=(150, 100))
    finally:
        estimate.plate_in_rig = old
    assert abs(m.sum() / (np.pi * 110.0 ** 2) - 1) < 0.03
    ys, xs = np.nonzero(m)
    assert abs(xs.mean() - 200) < 1 and abs(ys.mean() - 150) < 1
    assert (crop == m[100:200, 150:250]).all()


def test_points_past_the_lens_fold_do_not_fold_back_into_the_image():
    from hand_study import estimate
    lens = Lens(2280.0, 2280.0, 1920.0, 1080.0, (3840, 2160), (0.22, -0.86, 0.0, 0.0, 0.0))
    far = np.array([[1.5, 0.0, 1.0], [0.0, -2.0, 1.0], [3.0, 3.0, -5.0]]) * 300.0     # mm; the last one behind the camera
    raw = lens.project(far)
    assert raw[0, 0] < lens.cx, "lens.project folds it to the other side"
    uv = estimate.project_unfolded(lens, far)
    edge = lens.project(np.array([[estimate._fold_r(lens.distortion), 0.0, 1.0]]))[0, 0]
    assert uv[0, 0] >= edge - 1 and uv[1, 1] < lens.cy and uv[2, 0] > lens.cx and uv[2, 1] > lens.cy
    near = np.array([[0.2, 0.1, 1.0]]) * 300.0
    assert np.allclose(estimate.project_unfolded(lens, near), lens.project(near))
