"""The learned mask's switches (estimate.PLAIN_SEGMENT, SEGMENT_CROP; segment.BiRefNet's input size):
off, the segmenter sees the photo blacked outside the keep band as before and a solve records
nothing new; STUDY_PLAIN_SEGMENT=1, it sees the plain photo and the band cuts its mask afterwards;
STUDY_SEGMENT_CROP=1, its input is the hand's box; masks made at different sizes never mix."""
import sys
import types

import numpy as np
import pytest

from hand_study import estimate, segment

H, W = 120, 240
A, B = (slice(40, 70), slice(30, 60)), (slice(40, 70), slice(170, 200))


class Seg:
    """A learned segmenter stand-in: every pixel hand (in its box), the inputs it was given kept."""
    prompted = False

    def __init__(self):
        self.calls = []

    def prob(self, img, box=None):
        self.calls.append((img.copy(), box))
        p = np.zeros(img.shape[:2], np.float32)
        u0, v0, u1, v1 = box or (0, 0, img.shape[1], img.shape[0])
        p[v0:v1, u0:u1] = 1.0
        return p


def stub(monkeypatch):
    """A StudyFit over a 240 x 120 photo (test_skin_model.drawn_fit): the solve started at box A
    (x[0] = 0), the estimate at box B (x[0] = 1); keep is those boxes 10 px wider."""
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
    seg = Seg()
    monkeypatch.setattr(segment, "masker", lambda: seg)
    img = np.full((H, W, 3), 205, np.uint8)
    img += np.random.default_rng(0).integers(0, 8, img.shape, dtype=np.uint8)
    img[A] = 40
    return f, img, seg


def full_mask(view):
    m = np.zeros((H, W), bool)
    (u0, v0), (h, w) = view.offset, view.fg.shape
    m[v0:v0 + h, u0:u0 + w] = view.fg > 0
    return m


def test_off_the_segmenter_sees_the_photo_blacked_outside_the_keep_band(monkeypatch):
    assert not estimate.PLAIN_SEGMENT and not estimate.SEGMENT_CROP, "production: both off by default"
    f, img, seg = stub(monkeypatch)
    view = f.views_of([(0.0, img)])[0]
    keep = f.band(0.0, None, img.shape[:2])
    blacked = img.copy()
    blacked[~keep] = 0
    [(seen, box)] = seg.calls
    assert box is None and np.array_equal(seen, blacked)
    assert not (full_mask(view) & ~keep).any()


def test_plain_the_segmenter_sees_the_plain_photo_and_the_band_cuts_its_mask_after(monkeypatch):
    monkeypatch.setattr(estimate, "PLAIN_SEGMENT", True)
    f, img, seg = stub(monkeypatch)
    view = f.views_of([(0.0, img)])[0]
    [(seen, box)] = seg.calls
    assert box is None and np.array_equal(seen, img), "the plain photo"
    keep = f.band(0.0, None, img.shape[:2])
    m = full_mask(view)
    assert m.any() and not (m & ~keep).any(), "the keep band applied to the mask afterwards"
    assert m[A].all(), "the hand where the solve started is in the mask"


def test_crop_the_segmenter_sees_the_hand_s_box(monkeypatch):
    monkeypatch.setattr(estimate, "SEGMENT_CROP", True)
    f, img, seg = stub(monkeypatch)
    view = f.views_of([(0.0, img)])[0]
    [(seen, box)] = seg.calls
    assert box == f.hand_box(0.0, img.shape[:2], "a")
    u0, v0, u1, v1 = box
    R = estimate.lf.ROI_PX
    assert (u0, v0, u1, v1) == (max(A[1].start - R, 0), max(A[0].start - R, 0), min(B[1].stop + R, W), min(B[0].stop + R, H))
    assert not (full_mask(view) & ~f.band(0.0, None, img.shape[:2])).any()
    f.label = lambda x, angle, lens, shape, offset=(0, 0), cam="a": np.zeros(shape[:2], np.uint8)
    assert f.hand_box(0.0, (H, W)) == (0, 0, W, H), "no model in the photo: the whole photo"


def solved(monkeypatch):
    """StudyFit._solve's record on stubs (test_skin_model's round-two stub)."""
    f = estimate.StudyFit.__new__(estimate.StudyFit)
    f.joints, f.lo, f.hi = ["index_mcp"], np.array([-30.0]), np.array([100.0])
    f.spread, f.mode, f.provenance = {}, "link", {"hand_model": "skin"}
    f.rig = type("Rig", (), {"hand_study": {"mask_only_max": 0.2}})()
    f.lens, f.s, f.width, f.lens_s = type("L", (), {"size": (960, 540)})(), 1.0, 960, None
    f.weigh = lambda mode: None
    f.views_of = lambda frames: []
    f.search = lambda views, lens: None

    def fit(views, free_mount):
        return None, np.zeros(f.x.size)
    f.fit = fit
    f.per_view_rms = lambda views: [1.0]
    f.quality = lambda views: []
    f.observability = lambda angles, lens, shape, cams: np.zeros((1, 1))
    monkeypatch.setenv("STUDY_SEGMENTER", "birefnet:2048")
    out = f._solve([(0.0, None)], {"index_mcp": 20.0}, np.zeros(6), rounds=1, split=False)
    out.pop("solve_s")
    return out


def test_a_solve_records_the_switches_only_when_on(monkeypatch):
    off = solved(monkeypatch)
    assert off["segmenter"] == "birefnet:2048" and "plain_segment" not in off and "segment_crop" not in off
    monkeypatch.setattr(estimate, "PLAIN_SEGMENT", True)
    monkeypatch.setattr(estimate, "SEGMENT_CROP", True)
    on = solved(monkeypatch)
    assert on.pop("plain_segment") is True and on.pop("segment_crop") is True
    assert on == off


def test_a_solve_records_the_side_and_urdf_it_fitted(monkeypatch):
    from types import SimpleNamespace
    from pathlib import Path
    monkeypatch.setattr(estimate.StudyFit, "model", SimpleNamespace(side="left", urdf=Path("/x/urdf/orcahand_left.urdf")),
                        raising=False)
    out = solved(monkeypatch)
    assert (out["side"], out["urdf"]) == ("left", "orcahand_left.urdf")


# -- BiRefNet's input size and box ---------------------------------------------------------------

torch = pytest.importorskip("torch")


class FakeNet(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.conv = torch.nn.Conv2d(3, 1, 1)
        self.sizes = []

    def forward(self, x):
        self.sizes.append(tuple(x.shape[-2:]))
        return [self.conv(x)]


@pytest.fixture
def net(monkeypatch):
    class Auto:
        @staticmethod
        def from_pretrained(repo, revision=None, trust_remote_code=False):
            return FakeNet().half()
    monkeypatch.setitem(sys.modules, "transformers", types.SimpleNamespace(AutoModelForImageSegmentation=Auto))
    monkeypatch.setattr(torch.backends.mps, "is_available", lambda: False)
    return segment.BiRefNet


def test_masks_made_at_different_input_sizes_or_boxes_never_mix(net):
    s = net(long_side=64)
    img = np.random.default_rng(1).integers(0, 255, (96, 128, 3), dtype=np.uint8)
    a = s.prob(img)
    assert s.prob(img) is a and s.model.sizes == [(64, 64)], "the same photo at the same size: cached"
    s.long = 128
    b = s.prob(img)
    assert b is not a and s.model.sizes[-1] == (128, 128) and len(s.model.sizes) == 2, "another size: made again"
    c = s.prob(img, box=(16, 8, 80, 72))
    assert len(s.model.sizes) == 3, "the box: made again"
    assert c.shape == img.shape[:2] and not c[:8].any() and not c[:, :16].any() and not c[:, 80:].any()
    assert s.prob(img, box=(16, 8, 80, 72)) is c and len(s.model.sizes) == 3
    W_ = round(128 * segment.X_MAX)
    assert np.array_equal(s.prob(img, box=(0, 0, W_, 96)), b), "no box: the frame's left X_MAX"


def test_the_segmenter_s_input_size_comes_from_its_name(net, monkeypatch):
    monkeypatch.setattr(segment, "_model", None)
    monkeypatch.setenv("STUDY_SEGMENTER", "birefnet:2048")
    assert segment.masker().long == 2048
    monkeypatch.setattr(segment, "_model", None)
    monkeypatch.setenv("STUDY_SEGMENTER", "birefnet")
    assert segment.masker().long == 1024


def test_a_hand_run_s_workers_and_their_segmenter_come_from_the_environment(monkeypatch):
    """The console passes no --segmenter nor --workers: run_hand's defaults are STUDY_SEGMENTER, else
    birefnet, and STUDY_WORKERS, else 3."""
    from hand_study import run_hand
    monkeypatch.delenv("STUDY_SEGMENTER", raising=False)
    monkeypatch.delenv("STUDY_WORKERS", raising=False)
    a = run_hand.parser().parse_args([])
    assert (a.segmenter, a.workers) == ("birefnet", 3), "the console's run as before"
    monkeypatch.setenv("STUDY_SEGMENTER", "birefnet:2048")
    monkeypatch.setenv("STUDY_WORKERS", "2")
    a = run_hand.parser().parse_args([])
    assert (a.segmenter, a.workers) == ("birefnet:2048", 2), "fewer workers for the larger masks"
    assert run_hand.parser().parse_args(["--segmenter", "grabcut"]).segmenter == "grabcut"
