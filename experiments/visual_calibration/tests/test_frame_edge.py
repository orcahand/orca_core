"""A photo whose hand runs off the frame is left out of its pose's solve (estimate.FRAME_EDGE): its
mask on the image's border, found as the view is prepared, the view dropped before the first solve."""
from types import SimpleNamespace

import numpy as np
import pytest

from hand_study import estimate
from visual_calibration import live_fit as lf

H, W = 540, 960                 # camera a's 3840x2160 at the fit's 960 px


def crop(offset, size, at=None):
    """A crop's mask (h, w) = size at `offset` (u, v), with a 5x5 blob of hand at `at` (crop px)."""
    fg = np.zeros(size, np.uint8)
    if at is not None:
        fg[at[1]:at[1] + 5, at[0]:at[0] + 5] = 1
    return fg, np.array(offset)


@pytest.mark.parametrize("side,offset,size,at", [
    ("top", (300, 0), (200, 300), (100, 0)),
    ("bottom", (300, 340), (200, 300), (100, 195)),
    ("left", (0, 100), (200, 300), (0, 50)),
    ("right", (660, 100), (200, 300), (295, 50))])
def test_a_mask_on_each_border_of_the_frame_counts(side, offset, size, at):
    fg, off = crop(offset, size, at)
    assert estimate.frame_edge_px(fg, off, (H, W)) == 10, side        # 5 px along, FRAME_EDGE_PX deep
    moved = (at[0] + (3 if side == "left" else -3 if side == "right" else 0),
             at[1] + (3 if side == "top" else -3 if side == "bottom" else 0))
    fg, off = crop(offset, size, moved)
    assert estimate.frame_edge_px(fg, off, (H, W)) == 0, f"{side}: 3 px inside the frame, clear of it"


def test_a_crop_s_side_inside_the_frame_is_not_the_frame_edge():
    """The mask may reach the crop's side (the model's box + ROI_PX) where it is not the image's."""
    fg = np.ones((200, 300), np.uint8)
    assert estimate.frame_edge_px(fg, np.array([2, 2]), (H, W)) == 0
    assert estimate.frame_edge_px(fg, np.array([W - 302, H - 202]), (H, W)) == 0
    assert estimate.frame_edge_px(fg, np.array([1, 2]), (H, W)) == 200          # only the column at u 1
    corner = np.zeros((200, 300), np.uint8)
    corner[:5, :5] = 1
    assert estimate.frame_edge_px(corner, np.array([0, 0]), (H, W)) == 16, "a corner's pixels counted once"


def test_too_few_pixels_on_the_edge_are_not_the_hand_running_off_it():
    q = {"angle": 291.7, "mask_only": 0.05, "finger_missed": 0.0}
    assert not estimate.suspect([{**q, "frame_edge": estimate.FRAME_EDGE_MIN_PX - 1}])
    w, = estimate.suspect([{**q, "camera": "b", "frame_edge": estimate.FRAME_EDGE_MIN_PX}])
    assert w["kind"] == "frame_edge" and (w["angle"], w["camera"], w["px"]) == (291.7, "b", estimate.FRAME_EDGE_MIN_PX)
    assert w["text"] == "292° (camera b): the hand runs off the frame edge"


def test_the_view_prepared_carries_its_pixels_on_the_frame_edge():
    """GrabCut's mask stops 3 px short of the crop's sides (its seed's background), so for it the
    border is 3 px wider; a learned mask (segment.py: the view's probability map) is not cut."""
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.x = None
    fg, off = crop((300, 0), (200, 300), (100, 3))
    f._prepare = lambda img, angle, lens, cam: lf.View(angle, off, fg, fg, fg.astype(np.float32), np.zeros((0, 2)),
                                                       np.zeros((0, 2)), cam)
    f.keep = lambda *a: None
    f._plate_dont_care = lambda view, lens: view
    img = np.zeros((H, W, 3), np.uint8)
    assert f.prepare(img, 180.0, None).frame_edge == 10, "GrabCut: rows 3 and 4"
    f._prob = {estimate.frame_key((180.0, None, "a")): None}
    assert f.prepare(img, 180.0, None).frame_edge == 0, "a learned mask 3 px inside the frame is clear of it"
    fg[:3, 100:105] = 1
    assert f.prepare(img, 180.0, None).frame_edge == 10


def test_the_plate_on_the_frame_edge_is_not_the_hand_running_off_it():
    """A white plate segmented as hand, reaching the border (camera B), is left out of the count as
    quality() leaves it out of mask_only; the hand's own pixels there still count."""
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.x, f._prob = None, {estimate.frame_key((180.0, None, "b")): None}
    fg, off = crop((300, 340), (200, 300))
    fg[150:, :] = 1                                     # the plate, down to the frame's bottom
    plate = np.zeros(fg.shape, bool)
    plate[150:, :] = True
    f._prepare = lambda img, angle, lens, cam: lf.View(angle, off, fg, fg, fg.astype(np.float32), np.zeros((0, 2)),
                                                       np.zeros((0, 2)), cam)
    f.keep = lambda *a: None

    def on_plate(view, lens):
        view.plate = plate
        return view

    f._plate_dont_care = on_plate
    img = np.zeros((H, W, 3), np.uint8)
    assert f.prepare(img, 180.0, None, "b").frame_edge == 0
    plate[:, 100:105] = False                           # a finger over the plate's rim, to the border
    assert f.prepare(img, 180.0, None, "b").frame_edge == 10
    f._plate_dont_care = lambda view, lens: view        # no plate outline known: counted as before
    assert f.prepare(img, 180.0, None, "b").frame_edge == 600


def test_quality_reports_the_pixels_on_the_frame_edge_only_with_the_switch_on(monkeypatch):
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.ids, f.cloud, f.x, f.lens_s = {}, {}, None, None
    f.label = lambda x, angle, lens, shape, offset, cam: np.zeros(shape, np.uint8)
    fg, off = crop((300, 0), (200, 300), (100, 0))
    v = lf.View(180.0, off, fg, fg, fg.astype(np.float32), np.zeros((0, 2)), np.zeros((0, 2)), "a")
    v.frame_edge = 30
    assert f.quality([v])[0]["frame_edge"] == 30
    monkeypatch.setattr(estimate, "FRAME_EDGE", False)
    assert "frame_edge" not in f.quality([v])[0], "switched off: est.json's quality as before"


class Fit:
    """estimate.StudyFit, its own solve and rounds, with stand-ins for the segmenting and the fitting:
    each round's views on the frame edge from `rounds` ({(angle, camera): px} of the round at the start
    pose, of the round at the first round's solution: the same in every solve; given for more rounds,
    each round of each solve in turn, again from the first after the last), mask_only from `masks`
    {(angle, camera): share} (0.05 for the rest). `fitted`: the views each round fitted. The rig's
    calibration has cameras a, b."""

    def __init__(self, rounds=({}, {}), masks=None, hs=None):
        f = self.f = estimate.StudyFit.__new__(estimate.StudyFit)
        f.usable = lambda frames: frames
        f.cameras = {"a": None, "b": None}
        f.joints, f.lo, f.hi, f.spread, f.mode = [], np.zeros(0), np.zeros(0), {}, "area"
        f.lens, f.s, f.width, f.lens_s = SimpleNamespace(size=(3840, 2160)), 0.25, 960, None
        f.rig = SimpleNamespace(hand_study={**estimate.HAND_STUDY_DEFAULTS, **(hs or {})})
        f.weigh = lambda mode: None
        f.views_of = self.views_of
        f.search = lambda views, lens: self.fitted.append([(v.angle, v.camera) for v in views])
        f.fit = lambda views, free_mount: (None, np.zeros(6))
        f.per_view_rms = lambda views: [1.0] * len(views)
        f.observability = lambda angles, lens, shape, cams: np.zeros((1, 1))
        f.quality = self.quality
        self.rounds, self.masks, self.fitted, self.made = rounds, masks or {}, [], 0

    def views_of(self, frames):
        px = self.rounds[self.made % len(self.rounds)]
        self.made += 1
        return [SimpleNamespace(angle=f[0], camera=key(f)[1], frame_edge=px.get(key(f), 0)) for f in frames]

    def quality(self, views):
        return [{"angle": v.angle, **({"camera": v.camera} if v.camera != "a" else {}), "model_only": 0.0,
                 "finger_missed": 0.0, "mask_only": self.masks.get((v.angle, v.camera), 0.05),
                 **({"frame_edge": v.frame_edge} if estimate.FRAME_EDGE and v.frame_edge else {})} for v in views]


def key(f):
    return f[0], f[2] if len(f) > 2 else "a"


FRAMES = [(a, None) for a in (45.0, 112.5, 180.0)] + [(a, None, "b") for a in (45.0, 112.5, 180.0)]
ALL = [key(f) for f in FRAMES]


def test_a_view_off_the_frame_edge_is_left_out_before_the_fit_not_solved_again():
    fit = Fit(({(180.0, "a"): 40}, {(180.0, "a"): 40}))
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted == [[k for k in ALL if k != (180.0, "a")]] * 2 and out["solves"] == 1
    assert not out["suspect"] and out["n_views_all"] == 6 and out["angles"] == [45.0, 112.5, 45.0, 112.5, 180.0]
    d, = out["dropped_views"]
    assert (d["kind"], d["angle"], d["px"], d["text"]) == ("frame_edge", 180.0, 40, "180°: the hand runs off the frame edge")
    assert "frame_edge_views" not in out
    grazing = Fit(({(180.0, "a"): estimate.FRAME_EDGE_MIN_PX - 1},) * 2).f.solve(FRAMES, {}, None, split=False)
    assert not grazing["dropped_views"] and grazing["solves"] == 1


def test_a_view_off_the_frame_only_at_the_first_round_s_solution_goes_before_the_second_round():
    """The first round's crop follows the start pose, which may stop short of the frame's border."""
    fit = Fit(({}, {(112.5, "b"): 25}))
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted == [ALL, [k for k in ALL if k != (112.5, "b")]] and out["solves"] == 1
    assert [(d["kind"], d["angle"], d["camera"]) for d in out["dropped_views"]] == [("frame_edge", 112.5, "b")]


def test_with_a_bad_mask_the_pose_is_solved_again_without_both():
    fit = Fit(({(45.0, "b"): 30}, {}), masks={(180.0, "a"): 0.3})
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert out["solves"] == 2 and not out["suspect"]
    assert [(d["kind"], d["angle"]) for d in out["dropped_views"]] == [("frame_edge", 45.0), ("mask_only", 180.0)]
    assert fit.fitted[2] == [(45.0, "a"), (112.5, "a"), (112.5, "b"), (180.0, "b")]


def test_too_few_views_left_on_the_frame_make_the_pose_suspect_saying_why():
    both = {(45.0, "a"): 30, (112.5, "a"): 30}
    fit = Fit((both, both))
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted == [ALL, ALL] and out["solves"] == 1, "never left out below the rig's minimum: solved with them"
    few = out["suspect"][-1]
    assert few["kind"] == "few_views" and few["views"] == {"a": 1, "b": 3}
    assert few["text"] == "too few good views left (camera a 1; needs 2 a camera); left out: 2 hand off the frame edge"
    assert [w["kind"] for w in out["suspect"]] == ["frame_edge", "frame_edge", "few_views"]
    assert [(d["kind"], d["angle"]) for d in out["dropped_views"]] == [("frame_edge", 45.0), ("frame_edge", 112.5)]
    fit = Fit(({(45.0, "a"): 30}, {(112.5, "a"): 30}))                   # the second only at the solution
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted[1] == [k for k in ALL if k != (45.0, "a")] and out["suspect"][-1]["kind"] == "few_views"
    out = Fit(({(45.0, "a"): 30}, {}), masks={(112.5, "a"): 0.4}).f.solve(FRAMES, {}, None, split=False)
    assert out["suspect"][-1]["text"].endswith("left out: 1 hand off the frame edge, 1 mask not hand")
    three = Fit(({(45.0, "a"): 30},) * 2, hs={"min_views_per_camera": 3}).f.solve(FRAMES, {}, None, split=False)
    assert three["suspect"][-1]["text"].startswith("too few good views left (camera a 2; needs 3 a camera)")


def test_switched_off_the_views_off_the_frame_are_solved_as_before(monkeypatch):
    monkeypatch.setattr(estimate, "FRAME_EDGE", False)
    fit = Fit(({(180.0, "a"): 40},) * 2)
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted == [ALL, ALL] and out["solves"] == 1 and not out["dropped_views"] and not out["suspect"]
    monkeypatch.setattr(estimate, "FRAME_EDGE", True)
    monkeypatch.setattr(estimate, "DROP_VIEWS", False)
    fit = Fit(({(180.0, "a"): 40},) * 2)
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted == [ALL, ALL] and "dropped_views" not in out and "frame_edge_views" not in out
    assert [w["kind"] for w in out["suspect"]] == ["frame_edge"], \
        "STUDY_DROP_VIEWS=0: one solve with every view, the view off the frame makes the pose suspect"


def test_switched_off_a_pose_short_of_views_says_so_as_before(monkeypatch):
    monkeypatch.setattr(estimate, "FRAME_EDGE", False)
    out = Fit(masks={(45.0, "a"): 0.4, (112.5, "a"): 0.4}).f.solve(FRAMES, {}, None, split=False)
    assert out["suspect"][-1]["text"] == "too few good views left (camera a 1; needs 2 a camera)"


def test_full_only_lists_only_the_views_its_last_fit_left_out(monkeypatch):
    """STUDY_FULL_ONLY: a view off the frame in the first solve, back in the re-solve on the full-view
    set (not off the frame there), is not listed as left out."""
    monkeypatch.setattr(estimate, "FULL_ONLY", True)
    fit = Fit(({(180.0, "a"): 40}, {(180.0, "a"): 40}, {}, {}))
    cuts = [{}, {("b", 45.0): ["thumb_dp", -3.0]}, {("b", 45.0): ["thumb_dp", -3.0]}]
    fit.f.cut = lambda x, frames: cuts.pop(0)
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert fit.fitted[2] == [k for k in ALL if k != (45.0, "b")], "the re-solve on the full views, 180° a back in"
    assert out["dropped_views"] == [] and out["solves"] == 1 and not out["suspect"]
    fit = Fit(({(180.0, "a"): 40},) * 2)                                # off the frame in both: listed
    cuts = [{}, {("b", 45.0): ["thumb_dp", -3.0]}, {("b", 45.0): ["thumb_dp", -3.0]}]
    fit.f.cut = lambda x, frames: cuts.pop(0)
    out = fit.f.solve(FRAMES, {}, None, split=False)
    assert [(d["kind"], d["angle"]) for d in out["dropped_views"]] == [("frame_edge", 180.0)]
