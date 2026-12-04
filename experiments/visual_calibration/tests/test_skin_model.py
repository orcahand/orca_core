"""The hand as the camera sees it, with its silicone skin: every link is its printed part and its
skin (palm, proximal phalanges, fingertips) wherever the model is used (the fit, the collision
checks); the masks' band holds the pose a solve started from; and every solve says which model it
fitted (old bones-only solves name none)."""
import json

import numpy as np
import pytest

from visual_calibration import hand_model, live_fit as lf
from visual_calibration.hand_model import HandModel, description_root

pytestmark = pytest.mark.skipif(description_root() is None, reason="orcahand_description checkout not found")

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
SKINNED = {"carpals", *(f"{f}_{p}" for f in FINGERS for p in ("pp", "dp"))}


def bones_surface(model, link, spacing, seed=0):
    """A link's surface as the rig drew it before the skin: its printed part only."""
    return np.vstack([lf.surface(v.path, v.origin, v.scale, spacing, seed) for v in model.parts[link] if not v.skin])


@pytest.mark.parametrize("side", ["right", "left"])
def test_both_sides_have_palm_phalanx_and_fingertip_skins(side):
    m = HandModel.load(side)
    assert set(m.skins) == SKINNED
    for link, parts in m.parts.items():
        assert not parts[0].skin, f"{link}: the printed part comes first"
        assert [v.skin for v in parts] == [False] + [True] * (len(parts) - 1)
        assert all("skin" in v.path.name.lower() for v in m.skins.get(link, ()))
    assert {"forearm", "tower", "thumb_tp", "thumb_ap", "index_ap"} <= set(m.parts) - set(m.skins)
    for f in FINGERS:
        link, tip = m.fingertip(f)
        top = {v.skin: v.origin.apply_to_points(hand_model.read_stl(v.path) * v.scale)[:, 2].max() for v in m.parts[link]}
        assert tip[2] == max(top.values()), f"{f}: the tip is the furthest of the part and its skin"
        assert (tip[2] == top[True]) == (f == "thumb"), "the thumb's skin caps its tip; a finger's printed tip pokes out"


def test_the_fingertip_skin_is_the_same_mesh_for_every_hand():
    """One URDF per side for every hand (silicone and touch tips have the same shape): a better
    measured tip is a new mesh in orcahand_description and nothing else."""
    r, l = HandModel.load("right"), HandModel.load("left")
    for f in FINGERS:
        assert [v.path.name for v in r.skins[f"{f}_dp"]] == [v.path.name for v in l.skins[f"{f}_dp"]]


@pytest.fixture(scope="module")
def fit(tmp_path_factory):
    import shutil

    from visual_calibration.rig_config import RigConfig, get_rig_path
    path = tmp_path_factory.mktemp("rig") / "v1" / "camera-rig"
    shutil.copytree(get_rig_path(), path, ignore=shutil.ignore_patterns("camera_reference.yaml"))
    (path / "calibration.yaml").write_text("calibrated_at: null\nhistory: []\n")
    return lf.LiveHandFit(RigConfig.load(path=str(path)), spacing=3.0)


def test_every_link_s_cloud_is_its_part_and_its_skin_under_one_id(fit):
    m = fit.model
    assert list(fit.cloud) == list(m.parts) and fit.ids == {l: i + 1 for i, l in enumerate(m.parts)}
    for link, cloud in fit.cloud.items():
        parts = [lf.surface(v.path, v.origin, v.scale, 3.0) for v in m.parts[link]]
        assert np.array_equal(cloud, np.vstack(parts))
        if link in SKINNED:
            assert len(cloud) > len(parts[0]), f"{link}: its skin is in the cloud"
        assert len(fit.anchor[link]) == min(len(cloud), lf.ANCHORS * (4 if lf.group_of(link) < 2 else 1))
    # the skin widens what the camera sees: the open hand palm-on paints more pixels with it
    x = np.zeros(fit.x.size)
    lens = lf.scaled(fit.lens, 480 / fit.lens.size[0])
    shape = (round(fit.lens.size[1] * 480 / fit.lens.size[0]), 480)
    with_skin = (fit.label(x, 270.0, lens, shape) > 0).sum()
    saved = fit.cloud
    try:
        fit.cloud = {l: bones_surface(m, l, 3.0) for l in m.parts}
        bones = (fit.label(x, 270.0, lens, shape) > 0).sum()
    finally:
        fit.cloud = saved
    assert with_skin > 1.03 * bones


def test_the_planner_keeps_its_margins_on_the_printed_parts():
    """The planner's collision check (configs.Collider, plan.Builder) keeps the bones' margins, so
    the planned poses stay those planned before the skin: the thumb at the top of its range is
    planned although its fingertip skin comes within 4.1 mm of the palm skin."""
    from hand_study import configs
    c = configs.Collider()
    assert c.free({"thumb_mcp": 104.0})                  # a right hand's range top (hand-C's model ranges: 103.9)
    m = c.model
    for link, cloud in c.cloud.items():
        assert len(cloud) == len(bones_surface(m, link, 2.5)), f"{link}: the printed part only"


def test_the_collision_phase_s_geometry_is_skinned_too(monkeypatch):
    from hand_study import collision
    seen = []
    real = lf.link_surface
    monkeypatch.setattr(lf, "link_surface", lambda model, link, spacing, seed=0: seen.append(link) or real(model, link, spacing, seed))
    g = collision.Geometry(spacing=4.0, per_link=50)
    assert set(seen) == set(g.cloud) and SKINNED <= set(g.cloud)


# -- the masks' band ------------------------------------------------------------------------------

def band_fit():
    """A StudyFit stub whose model at pose x is a box at column 10 * x[0] (keep and label)."""
    from hand_study import estimate
    f = estimate.StudyFit.__new__(estimate.StudyFit)

    def at(x, shape):
        m = np.zeros(shape, bool)
        c = int(10 * x[0])
        m[10:20, c:c + 5] = True
        return m
    f.keep = lambda x, angle, lens, shape, cam="a": at(x, shape)
    f.label = lambda x, angle, lens, shape, offset=(0, 0), cam="a": at(x, shape).astype(np.uint8)
    f.x, f.x_assumed = np.array([1.0]), None
    return f, at


def test_the_band_holds_the_assumed_pose_and_the_estimate():
    f, at = band_fit()
    shape = (30, 60)
    assert np.array_equal(f.band(0.0, None, shape), at(f.x, shape)), "outside a solve: the estimate's"
    f.x_assumed = np.array([1.0])
    assert np.array_equal(f.band(0.0, None, shape), at(f.x, shape))
    f.x, f.x_assumed = np.array([4.0]), np.array([1.0])            # round 2: the estimate moved
    assert np.array_equal(f.band(0.0, None, shape), at([1.0], shape) | at([4.0], shape))
    assert np.array_equal(f.band_label(0.0, None, shape) > 0, at([1.0], shape) | at([4.0], shape))
    f.keep = lambda x, angle, lens, shape, cam="a": None                # no cut (STUDY_Z_CUT_MM=0)
    assert f.band(0.0, None, shape) is None


def test_round_two_re_seeds_round_the_assumed_pose_too(monkeypatch):
    """_solve: the masks of every round are drawn round the pose it started from as well as the
    estimate; afterwards (the viewer's overlays) only the estimate."""
    from hand_study import estimate
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.joints, f.lo, f.hi = ["index_mcp"], np.array([-30.0]), np.array([100.0])
    f.spread, f.mode, f.provenance = {}, "link", {"hand_model": "skin", "orcahand_description": "abc"}
    f.rig = type("Rig", (), {"hand_study": {"mask_only_max": 0.2}})()
    f.lens, f.s, f.width, f.lens_s = type("L", (), {"size": (960, 540)})(), 1.0, 960, None
    seen = []
    f.weigh = lambda mode: None
    f.views_of = lambda frames: seen.append([x.copy() for x in f.band_poses()]) or []
    f.search = lambda views, lens: None

    def fit(views, free_mount):
        f.x = f.x + np.r_[np.zeros(6), 7.0]
        return None, np.zeros(f.x.size)
    f.fit = fit
    f.per_view_rms = lambda views: [1.0]
    f.quality = lambda views: []
    f.observability = lambda angles, lens, shape, cams: np.zeros((1, 1))
    out = f._solve([(0.0, None)], {"index_mcp": 20.0}, np.zeros(6), rounds=2, split=False)
    start = np.r_[np.zeros(6), 20.0]
    assert [len(s) for s in seen] == [1, 2]
    assert np.array_equal(seen[0][0], start)
    assert np.array_equal(seen[1][0], start) and np.array_equal(seen[1][1], np.r_[np.zeros(6), 27.0])
    assert f.x_assumed is None and f.band_poses()[0] is f.x
    assert out["hand_model"] == "skin" and out["orcahand_description"] == "abc"


def drawn_fit(monkeypatch):
    """A StudyFit stub over a 240 x 120 photo whose hand (dark) is where the solve started (box A,
    x[0] = 0) while the estimate has moved 110 px away (box B, x[0] = 1): label and keep are those
    boxes (keep 10 px wider); the masks are made by the real views_of / prepare."""
    from hand_study import estimate, segment
    H, W = 120, 240
    A, B = (slice(40, 70), slice(30, 60)), (slice(40, 70), slice(170, 200))

    def at(x, shape, pad=0):
        m = np.zeros(shape[:2], bool)
        r, c = A if x[0] == 0 else B
        m[r.start - pad:r.stop + pad, c.start - pad:c.stop + pad] = True
        return m
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.label = lambda x, angle, lens, shape, offset=(0, 0), cam="a": at(x, shape).astype(np.uint8)
    f.keep = lambda x, angle, lens, shape, cam="a": at(x, shape, 10)
    f.plate, f.mode, f.width, f.cameras, f.lens, f.lens_s = None, "area", W, {"a": None}, None, None
    f.x, f.x_assumed = np.array([1.0]), np.array([0.0])
    monkeypatch.setattr(segment, "masker", lambda: None)
    img = np.full((H, W, 3), 205, np.uint8)
    img += np.random.default_rng(0).integers(0, 8, img.shape, dtype=np.uint8)
    img[A] = 40
    return f, img, at(np.array([0.0]), (H, W))


def on_hand(view, hand) -> float:
    """The share of the photo's hand (box A) inside the view's mask."""
    full = np.zeros(hand.shape, bool)
    (u0, v0), (h, w) = view.offset, view.fg.shape
    full[v0:v0 + h, u0:u0 + w] = view.fg > 0
    return float((full & hand).sum() / hand.sum())


@pytest.mark.parametrize("masks", ["grabcut", "white", "learned"])
def test_every_mask_is_drawn_round_the_start_pose_too(monkeypatch, masks):
    """views_of / prepare (GrabCut, STUDY_WHITE_PARTS) / _prepare_learned crop, seed and band the mask
    round the start pose and the estimate: the hand where the solve started stays in round 2's mask.
    Round the estimate alone it would be cut away."""
    from hand_study import estimate
    f, img, hand = drawn_fit(monkeypatch)
    if masks == "white":
        monkeypatch.setattr(estimate, "WHITE", (90.0, -50.0))
    if masks == "learned":
        f._prob = {estimate.frame_key((0.0, None, "a")): hand.astype(np.float32)}
        views = [f.prepare(img, 0.0, None)]
    else:
        views = f.views_of([(0.0, img)])
    assert on_hand(views[0], hand) > 0.9, masks
    f.x_assumed = None                                           # the estimate alone
    if masks == "learned":
        alone = f.prepare(img, 0.0, None)
    else:
        alone = f.views_of([(0.0, img)])[0]
    assert on_hand(alone, hand) == 0.0, masks


def test_a_view_s_grabcut_does_not_depend_on_what_ran_before(monkeypatch):
    """GrabCut's k-means starts from OpenCV's global RNG: StudyFit seeds it from each view's frame
    key, so a worker's est.json does not depend on how many GrabCuts it ran before."""
    import cv2
    from hand_study import estimate
    f, img, hand = drawn_fit(monkeypatch)
    f.cameras = {"a": None, "b": None}
    seeds = []
    real = cv2.setRNGSeed
    monkeypatch.setattr(cv2, "setRNGSeed", lambda s: seeds.append(s) or real(s))
    first = f.views_of([(0.0, img), (45.0, img, "b")])
    cv2.randu(np.zeros((1000, 1), np.float32), 0, 1)              # the process's RNG moved on
    again = f.views_of([(0.0, img), (45.0, img, "b")])
    assert seeds == [estimate.grabcut_seed(0.0), estimate.grabcut_seed(45.0, "b")] * 2
    assert estimate.grabcut_seed(0.0) != estimate.grabcut_seed(45.0, "b") != estimate.grabcut_seed(45.0)
    for a, b in zip(first, again):
        assert np.array_equal(a.fg, b.fg) and np.array_equal(a.edges, b.edges)


# -- what a run records ---------------------------------------------------------------------------

def test_a_solve_records_the_skinned_model_and_its_commit(monkeypatch):
    monkeypatch.delenv(hand_model.DESCRIPTION_ENV, raising=False)
    assert hand_model.provenance() == {"hand_model": "skin", "orcahand_description": hand_model.bundled_commit()}
    assert hand_model.bundled_commit()


def test_a_description_checkout_records_its_head(tmp_path, monkeypatch):
    import shutil
    import subprocess
    if not shutil.which("git"):
        pytest.skip("no git")
    root = tmp_path / "desc"
    (root / "v2" / "models" / "urdf").mkdir(parents=True)
    (root / "v2" / "models" / "urdf" / "a.urdf").write_text("<robot/>")
    git = ["git", "-C", str(root), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run([*git, "init", "-q"], check=True)
    subprocess.run([*git, "add", "."], check=True)
    subprocess.run([*git, "commit", "-qm", "x"], check=True)
    head = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, check=True).stdout.strip()
    monkeypatch.setenv(hand_model.DESCRIPTION_ENV, str(root))
    assert hand_model.provenance()["orcahand_description"] == head
    (root / "v2" / "models" / "urdf" / "a.urdf").write_text("<robot name='x'/>")
    assert hand_model.description_commit() == head + "+dirty"


def test_the_ranges_and_the_accuracy_name_the_model_their_solves_fitted(tmp_path, monkeypatch):
    from hand_study import analysis, hardstops, paths, run_hand
    s = tmp_path / "s"
    for pid, est in (("a", {"hand_model": "skin", "orcahand_description": "c1"}), ("b", {"hand_model": "skin",
                                                                                         "orcahand_description": "c1"})):
        (s / "configs" / pid).mkdir(parents=True)
        (s / "configs" / pid / "est.json").write_text(json.dumps(est))
    assert analysis.hand_model_of([s]) == {"hand_model": "skin", "orcahand_description": "c1"}
    (s / "configs" / "old").mkdir()
    (s / "configs" / "old" / "est.json").write_text(json.dumps({"joints": {}}))     # a bones-only solve
    assert analysis.hand_model_of([s]) == {"hand_model": "mixed: bones, skin", "orcahand_description": "c1"}
    assert analysis.hand_model_of([tmp_path / "none"]) == {"hand_model": None, "orcahand_description": None}
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"rig": "rig-1"})
    src = hardstops.source_of({"sessions": ["t-N07-short"], "run": "q1", "hand_model": "skin"})
    assert src.endswith(", calibration q1, hand model skin")
    m = run_hand.SOURCE.match(src)
    assert m and m["rig"] == "rig-1", "run_hand still finds the run that measured the ranges"
    assert "hand model" not in hardstops.source_of({"sessions": ["x"], "run": "q1"})
