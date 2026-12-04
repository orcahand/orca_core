"""Joint angles of one configuration from its multi-view photos (the mount held fixed, or
solved with it), with per-joint uncertainty and a view-split consistency check.

Frames are (plate angle, image) of camera "a", or (plate angle, image, camera) of any camera;
meta.json views carry `camera` (missing: "a"). Every camera's views join the one fit."""

from __future__ import annotations

import json
import os
import time
import zlib
from pathlib import Path

import numpy as np

from hand_study import segment
from visual_calibration import live_fit as lf
from visual_calibration.live_fit import LiveHandFit, scaled
from visual_calibration import hand_model as _hand_model
from visual_calibration import overlay as _overlay
from visual_calibration.rig_config import DEFAULT_CAMERA, HAND_STUDY_DEFAULTS, RigConfig
from visual_calibration.rig_config import plate_outline as _plate_outline
from visual_calibration.solve import least_squares

WIDTH = 960
SPACING_MM = 0.9
ITERS = 12
FULL_ONLY = os.environ.get("STUDY_FULL_ONLY", "0") != "0"     # off by default: the rule cost accuracy on hand-G
FULL_MARGIN_PX = 5.0        # fit px: a view counts only if every link projects this far inside the image
MIN_FULL_VIEWS = 2
EXEMPT = ("forearm",)       # the stand's forearm mesh runs out of every view by design
# Light parts (hand-F's white tips and shells): GrabCut alone loses them against the cupboard
# when they are a small share of the crop; they are bluish (Lab b < 0) where the cupboard is
# not (b > 0), so near the model they are hand for sure. "L_MIN,B_MAX" or empty (off).
WHITE = tuple(map(float, os.environ["STUDY_WHITE_PARTS"].split(","))) if os.environ.get("STUDY_WHITE_PARTS") else None
# Only the hand and the tower's top are used: the fit ignores everything farther than KEEP_PAD_PX
# (fit px) from the model's geometry above Z_CUT_MM (plate frame), so floor, cables and the
# connector never enter the segmentation or the residual. 0 = off.
Z_CUT_MM = float(os.environ.get("STUDY_Z_CUT_MM", "90"))
KEEP_PAD_PX = int(os.environ.get("STUDY_KEEP_PAD_PX", str(lf.ROI_PX)))
# Mask options for a learned segmenter (off: production). STUDY_PLAIN_SEGMENT=1: the segmenter sees
# the plain photo, not the one blacked outside that keep band; the band still cuts the mask and its
# edges afterwards (prepare -> _clip), as it does with the blacking (the M1 re-solves, 30 Nov).
# STUDY_SEGMENT_CROP=1: BiRefNet's input is the hand's box (the model at the band poses, lf.ROI_PX
# round it, as prepare crops), not the frame's left three quarters, at its LONG_SIDE.
PLAIN_SEGMENT = os.environ.get("STUDY_PLAIN_SEGMENT", "0") != "0"
SEGMENT_CROP = os.environ.get("STUDY_SEGMENT_CROP", "0") != "0"
# Weighting of the per-pose joint fits (mount fixed): "link" = every link counts the same, anchors
# (ANCHORS each) and mask samples (normalised per link, assigned to the nearest link of the model at
# the round's start pose); "tips2"/"tips4" = link with the distal links x2/x4; "area" = live_fit's
# (palm and tower anchors x4, mask samples even over the area). The tower and forearm carry no joint
# information and count 0 except in "area". Solves with the mount free (the baseline) always use "area".
WEIGHTS = os.environ.get("STUDY_WEIGHTS", "link").strip().lower()
DROP_LINKS = tuple(filter(None, os.environ.get("STUDY_DROP_LINKS", "").replace(" ", "").split(",")))
NO_JOINT_INFO = ("forearm", "tower")
TIP_MULT = {"tips2": 2, "tips4": 4}
W2_MAX = 10.0               # a barely visible link's samples weigh at most this (squared) over their area weight
MIN_LINK_SAMPLES = 10


_PLATE: dict = {}


def frame(f) -> tuple:
    """(angle, image, camera) of a frame (angle, image) or (angle, image, camera)."""
    return (f[0], f[1], f[2] if len(f) > 2 else DEFAULT_CAMERA)


def grabcut_seed(angle: float, cam: str = DEFAULT_CAMERA) -> int:
    """The seed of OpenCV's RNG for a view's GrabCut (its k-means starts from that global RNG): from
    the view's frame key, so a solve's masks (its est.json) do not depend on how many GrabCuts ran
    before it in the worker: each view's GrabCut starts from the same state in every solve of it."""
    return zlib.crc32(key_name(frame_key((round(float(angle), 1), None, cam))).encode()) & 0x7FFFFFFF   # a C int


def frame_key(f):
    """A frame's key: its angle for camera "a" (as single-camera results always had), else (camera, angle)."""
    a, _, c = frame(f)
    return a if c == DEFAULT_CAMERA else (c, a)


def key_name(k) -> str:
    return f"{k:g}" if not isinstance(k, tuple) else f"{k[0]}:{k[1]:g}"


def plate_in_rig(rig, angle: float):
    """overlay.plate_in_rig, cached: it re-reads calibration.yaml on every call (31 ms since the rig
    file keeps its history, ~7000 calls per solve = 3.5 min); refreshed when the file changes."""
    key = (os.stat(rig.calibration_path).st_mtime, round(float(angle), 4))
    if key not in _PLATE:
        if len(_PLATE) > 4096:
            _PLATE.clear()
        _PLATE[key] = _overlay.plate_in_rig(rig, angle)
    return _PLATE[key]


lf.plate_in_rig = plate_in_rig          # live_fit's projections use it too

# The turntable plate in the photos: a white plate (rev7) is hand to a segmenter that also takes a
# white-skinned hand (hand-C, 28 Nov: 10-12 % of camera B's masks); rev9 (2 Dec) is green, r 125.
# Where the plate's outline is known (config.yaml plate.outline of plate.model), mask pixels on it
# that the model does not explain are don't-care: no fit cost, not "not hand", not frame edge. Kept:
# those within PLATE_PAD_PX (fit px) of the model at the round's start pose, so the hand's base in
# front of the plate still pulls the fit.
PLATE_PAD_PX = float(os.environ.get("STUDY_PLATE_PAD_PX", "3"))
PLATE_MARGIN_PX = 2         # fit px round the projected outline
PLATE_SEGMENTS = 180


def plate_outline(rig) -> dict | None:
    """The plate on the turntable as {radius_mm, z_under_mm}: a disc round the axis from its top face
    (z 0) down to z_under_mm (plate frame), from config.yaml / rig.yaml plate.outline[plate.model];
    None for model none (or a rig copy from before `plate:`): masks scored as they come. A model
    without an outline raises (rig_config.plate_outline), never None."""
    return _plate_outline(rig.raw)


PLATE_MODEL_ENV = "STUDY_PLATE_MODEL"   # re-solve with this plate (rev7, rev9, none), whatever the run recorded
_PLATE_FALLBACK_SAID: set = set()


def run_plate(rig, info: dict | None = None) -> tuple[dict | None, str]:
    """The plate outline a solve of this process's run masks with, and where it comes from:
    - $STUDY_PLATE_MODEL when set: that model's outline in the rig's config (re-solving an old run
      whose run.yaml has no plate, or says the wrong one);
    - else the plate the run recorded at its start (run.yaml `plate`, paths.new_run): what was on the
      turntable when the photos were taken (3 Dec: a rev7 run re-solved after the switch to rev9
      would otherwise get rev9's r 125);
    - else the rig's plate now (rig.yaml / config.yaml), for runs from before the record and outside
      a run; said once per run in each solving process's log, since it may not be the plate in the photos.
    An override that differs from the run's recorded plate is said the same way (left set in a
    console's environment it would go into every new run's solver_env and beat its record).
    `info`: the run's run.yaml (default this process's, paths.run_info)."""
    from hand_study import paths
    from visual_calibration.rig_config import plate_record, recorded_outline
    model = os.environ.get(PLATE_MODEL_ENV, "").strip()
    info = paths.run_info() if info is None else info
    rec = info.get("plate")
    run = str(info.get("tag") or info.get("started") or "") if info else ""
    if model:
        outline = _plate_outline({"plate": {**(rig.raw.get("plate") or {}), "model": model}})
        if isinstance(rec, dict) and rec.get("model") != model and run and run not in _PLATE_FALLBACK_SAID:
            _PLATE_FALLBACK_SAID.add(run)
            print(f"plate: run {run} recorded plate {rec.get('model')}, but {PLATE_MODEL_ENV}={model} is set: "
                  f"masking with {model}, outline {outline}", flush=True)
        return outline, f"{PLATE_MODEL_ENV}={model}"
    if isinstance(rec, dict) and "outline" in rec:
        return recorded_outline(rec), f"run.yaml (plate {rec.get('model')})"
    now = plate_record(rig.raw)
    where = f"the rig's plate now (plate {now['model']})"
    if run and run not in _PLATE_FALLBACK_SAID:            # in a run that did not record its plate
        _PLATE_FALLBACK_SAID.add(run)
        print(f"plate: run {run} has no plate in its run.yaml: masking with {where}, outline {now['outline']}; "
              f"set {PLATE_MODEL_ENV} if its photos show another", flush=True)
    return now["outline"], where


def _fold_r(distortion: tuple) -> float:
    """The normalised radius at which the lens's radial distortion stops growing (projections beyond
    it fold back into the image), at most 3."""
    k1, k2, _, _, k3 = (tuple(distortion) + (0.0,) * 5)[:5]
    r = np.linspace(0.0, 3.0, 3001)
    rd = r * (1 + r ** 2 * (k1 + r ** 2 * (k2 + r ** 2 * k3)))
    bad = np.nonzero(np.diff(rd) <= 0)[0]
    return float(r[bad[0]]) if len(bad) else 3.0


def project_unfolded(lens, P: np.ndarray) -> np.ndarray:
    """lens.project, the points beyond the lens model's fold (or behind the camera) pulled in radially
    to it: they land at the lens model's outermost radius on their own side instead of folding back
    across the image (the fit's lenses: no fold within r 3, so no change)."""
    behind = P[:, 2] <= 1.0
    z = np.where(behind, 1.0, P[:, 2])
    x, y = P[:, 0] / z, P[:, 1] / z
    r = np.maximum(np.hypot(x, y), 1e-12)
    edge = 0.999 * _fold_r(lens.distortion)
    s = np.where(behind, edge / r, np.minimum(1.0, edge / r))
    return lens.project(np.c_[x * s, y * s, np.ones(len(x))])


RIG_AT = os.environ.get("STUDY_RIG_AT", "")         # refit old photos: the rig calibration in force then


def rig_at(calibrated_at: str = RIG_AT) -> RigConfig:
    """The rig, or with `calibrated_at` (a `history` entry of calibration.yaml) a copy of it with that
    calibration (in the rig's folder, calibrations/): photos are fitted with the rig calibration they were shot with."""
    from hand_study import paths
    rig = RigConfig.load(rig_id=paths.run_rig_id())
    if not calibrated_at:
        return rig
    import shutil
    import yaml
    d = Path(rig.own_file("calibrations")) / calibrated_at.replace(":", "")
    if not (d / "calibration.yaml").exists():
        cal = yaml.safe_load(Path(rig.calibration_path).read_text())
        old = [h for h in cal.get("history") or [] if h.get("calibrated_at") == calibrated_at]
        if not old:
            raise ValueError(f"no rig calibration {calibrated_at!r} in the history of {rig.calibration_path}")
        shutil.copytree(rig.path, d, dirs_exist_ok=True)
        if rig.local:                                   # the rig's own values (rig.yaml) with it
            shutil.copy2(rig.local_path, d / "rig.yaml")
        cal = {**{k: v for k, v in cal.items() if k != "history"}, **{k: v for k, v in old[0].items() if v is not None}}
        (d / "calibration.yaml").write_text(yaml.safe_dump(cal, sort_keys=False))
    return RigConfig.load(path=str(d))


def run_side() -> str:
    """The side ("right" | "left") of the hand this process's run measures: its run.yaml `side` (what
    the run was started for), else its model (orcahand-left, ...); a model name that names no side:
    the run's hand config's `type` ($STUDY_ROM_CONFIG, the run's bench copy); "right" outside a run
    (as before sides)."""
    from hand_study import paths
    info = paths.run_info()
    if info.get("side") in _overlay.SIDES:
        return info["side"]
    name = str(info.get("model") or "").strip().lower()
    if name in _overlay.SIDES or name.endswith(("-left", "_left", "-right", "_right")):
        return _overlay.hand_side(name)
    cfg = os.environ.get("STUDY_ROM_CONFIG")
    if cfg and Path(cfg).is_file():
        from orca_core.utils.utils import read_yaml
        side = (read_yaml(cfg) or {}).get("type")
        if side in _overlay.SIDES:
            return side
    return "right"


class StudyFit(LiveHandFit):
    x_assumed: np.ndarray | None = None     # during a solve: the pose it started from (band_poses)
    provenance: dict = {}                    # what the solves fit (est.json): hand_model.provenance()
    plate_from: str | None = None            # where self.plate comes from (run_plate; est.json plate_from)

    def __init__(self, width: int = WIDTH, spacing: float = SPACING_MM, side: str | None = None):
        """side: the hand's ("right" | "left": its URDF and its reference.hand_mount); None: the
        run's (run_side)."""
        super().__init__(rig_at(RIG_AT), side=side or run_side(), spacing=spacing)
        self.width = width
        self.s = width / self.lens.size[0]
        self.lens_s = scaled(self.lens, self.s)
        self._anchor_area = self.anchor
        self.mode = "area"
        self._unweighted = False
        self.plate, self.plate_from = run_plate(self.rig)
        self.provenance = _hand_model.provenance()

    def link_mult(self, link: str, mode: str) -> float:
        if link in DROP_LINKS:
            return 0.0
        if mode == "area":
            return 1.0
        if link in NO_JOINT_INFO:
            return 0.0
        return float(TIP_MULT.get(mode, 1)) if link.endswith("_dp") else 1.0

    def weigh(self, mode: str) -> None:
        """Anchors for the weighting `mode` (see WEIGHTS)."""
        if mode not in ("area", "link", *TIP_MULT):
            raise ValueError(f"STUDY_WEIGHTS={mode!r}: use link, area, tips2 or tips4")
        self.mode = mode
        if mode == "area":
            self.anchor = {l: a if l not in DROP_LINKS else a[:0] for l, a in self._anchor_area.items()}
        else:
            rng = np.random.default_rng(0)
            self._anchor_idx = {l: rng.permutation(len(c))[:int(lf.ANCHORS * self.link_mult(l, mode))]
                                for l, c in self.cloud.items()}
            self.anchor = {l: self.cloud[l][i] for l, i in self._anchor_idx.items()}
        self.n_anchor = sum(len(a) for a in self.anchor.values())

    def fg_weights(self, view: "lf.View") -> np.ndarray | None:
        """Per mask sample, the weight that makes every link count the same (mode != area), or that
        drops DROP_LINKS (area); None: all 1."""
        if self.mode == "area" and not DROP_LINKS or not len(view.fg_px):
            return None
        cv2 = lf._cv2()
        lab = self.label(self.x, view.angle, self.lens_s, view.fg.shape, view.offset, view.camera)
        k = np.ones((3, 3), np.uint8)
        for _ in range(int(lf.CAP_PX)):               # the nearest link within the distance cap
            empty = lab == 0
            if not empty.any():
                break
            grown = cv2.dilate(lab, k)
            lab[empty] = grown[empty]
        name = {i: l for l, i in self.ids.items()}
        links = [name.get(int(i)) for i in lab[view.fg_px[:, 1], view.fg_px[:, 0]]]
        w2 = np.ones(len(links))
        mult = {l: self.link_mult(l, self.mode) for l in set(links) if l}
        if self.mode == "area":
            for i, l in enumerate(links):
                w2[i] = mult[l] if l else 1.0
            return np.sqrt(w2)
        n = {l: links.count(l) for l in mult}
        use = {l: m for l, m in mult.items() if m > 0 and n[l] >= MIN_LINK_SAMPLES}
        n_use = sum(n[l] for l in use)
        tot = sum(use.values())
        for i, l in enumerate(links):
            if l is None:
                continue
            if mult[l] == 0:
                w2[i] = 0.0
            elif l in use:
                w2[i] = min(use[l] * n_use / (n[l] * tot), W2_MAX)
        return np.sqrt(w2)

    def _terms(self, uv: np.ndarray, lab: np.ndarray, view: "lf.View") -> np.ndarray:
        r = super()._terms(uv, lab, view)
        w = None if self._unweighted else getattr(view, "w_fg", None)
        if w is not None:
            r[len(uv):len(uv) + len(w)] *= w
        return r

    def _rms(self, x, view, lens) -> float:
        """The silhouette misfit (px) always unweighted, with live_fit's anchors: comparable across weightings."""
        mode = self.mode
        self.weigh("area")
        self._unweighted = True
        try:
            return super()._rms(x, view, lens)
        finally:
            self._unweighted = False
            self.weigh(mode)

    def views_of(self, frames: list[tuple[float, np.ndarray]]) -> list:
        cv2 = lf._cv2()
        seg = segment.masker()                   # None: GrabCut (the default)
        self._prob = {}
        out = []
        for f in self.usable(frames):
            angle, img, cam = frame(f)
            if not PLAIN_SEGMENT:
                keep = self.band(angle, self.lens, img.shape[:2], cam)     # crop -> segment -> _clip:
                if keep is not None:                                        # no segmenter sees floor or cables
                    img = img.copy()
                    img[~keep] = 0
            if seg is not None:                  # cached per (cropped) photo
                if seg.prompted:
                    p = seg.prob(img, self.label(self.x, angle, self.lens, img.shape[:2], cam=cam), self.ids)
                elif SEGMENT_CROP:
                    p = seg.prob(img, box=self.hand_box(angle, img.shape[:2], cam))
                else:
                    p = seg.prob(img)
                self._prob[frame_key(f)] = cv2.resize(p, (self.width, round(p.shape[0] * self.width / p.shape[1])),
                                                      interpolation=cv2.INTER_AREA)
            if img.shape[1] != self.width:
                img = cv2.resize(img, (self.width, round(img.shape[0] * self.width / img.shape[1])),
                                 interpolation=cv2.INTER_AREA)
            v = self.prepare(img, angle, self.lens_s, cam)
            v.w_fg = self.fg_weights(v)
            out.append(v)
        return out

    def hand_box(self, angle: float, shape, cam: str = DEFAULT_CAMERA) -> tuple[int, int, int, int]:
        """(u0, v0, u1, v1) in a photo of `shape`: the box prepare crops (the model at the band poses,
        lf.ROI_PX fit px round it), at the photo's scale; the whole photo when the model is not in it."""
        H, W = shape[:2]
        h = round(H * self.width / W)
        est = self.band_label(angle, self.lens_s, (h, self.width), cam)
        ys, xs = np.nonzero(est)
        if not len(xs):
            return 0, 0, W, H
        R, k = lf.ROI_PX, W / self.width
        return (max(int((xs.min() - R) * k), 0), max(int((ys.min() - R) * k), 0),
                min(int(np.ceil((xs.max() + R + 1) * k)), W), min(int(np.ceil((ys.max() + R + 1) * k)), H))

    def usable(self, frames) -> list:
        """The frames of cameras the rig calibration has (a camera not yet solved would only mislead)."""
        return [f for f in frames if frame(f)[2] in self.cameras]

    def keep(self, x: np.ndarray, angle: float, lens, shape, cam: str = DEFAULT_CAMERA) -> np.ndarray | None:
        """The pixels the fit may use: within KEEP_PAD_PX (at the fit scale) of the model above Z_CUT_MM."""
        if Z_CUT_MM <= 0:
            return None
        cv2 = lf._cv2()
        pose = self.cam if cam == DEFAULT_CAMERA else self.cameras[cam][1]
        lens = self.lens_of(cam, lens)
        hand, to_cam = self.hand_in_plate(x), pose.inverse() @ plate_in_rig(self.rig, angle)
        pts = []
        for l, p in self.model.link_poses(self.q_of(x)).items():
            if l in self.cloud:
                X = (hand @ lf.Transform.from_rotation_translation(p.rotation, p.translation * 1000.0)).apply_to_points(self.cloud[l])
                pts.append(X[X[:, 2] >= Z_CUT_MM])
        if not sum(map(len, pts)):
            return None
        P = to_cam.apply_to_points(np.vstack(pts))
        h, w = shape
        f = max(1, round(w / self.width))         # drawn at the fit scale, then scaled up (a 4K dilation costs ~1.4 s)
        hs, ws = -(-h // f), -(-w // f)
        uv = np.floor(lens.project(P[P[:, 2] > 1.0]) / f).astype(int)
        uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < ws) & (uv[:, 1] >= 0) & (uv[:, 1] < hs)]
        m = np.zeros((hs, ws), np.uint8)
        m[uv[:, 1], uv[:, 0]] = 1
        r = max(1, round(KEEP_PAD_PX * w / self.width / f))
        m = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
        if f > 1:
            m = cv2.resize(m, (ws * f, hs * f), interpolation=cv2.INTER_NEAREST)[:h, :w]
        return m > 0

    def band_poses(self) -> list[np.ndarray]:
        """The poses the masks are drawn round (band: the keep cut; band_label: every mask's crop and
        band, learned, GrabCut and STUDY_WHITE_PARTS, and GrabCut's seeds): the estimate, and during a
        solve also the pose it started from (the assumed one). Round 2 re-seeds the masks from round
        1's pose; drawn round that alone, a part round 1 put wrong (the fingertip skin pulling a joint)
        would lose the photo's evidence against it. Not the prompted segmenter's (HQ-SAM) prompt: the
        estimate's link labels."""
        x0 = self.x_assumed
        return [self.x] if x0 is None or np.array_equal(x0, self.x) else [x0, self.x]

    def band(self, angle: float, lens, shape, cam: str = DEFAULT_CAMERA) -> np.ndarray | None:
        """keep() round every band pose, together (None: no cut)."""
        out = None
        for x in self.band_poses():
            m = self.keep(x, angle, lens, shape, cam)
            if m is None:
                return None
            out = m if out is None else out | m
        return out

    def band_label(self, angle: float, lens, shape, cam: str = DEFAULT_CAMERA) -> np.ndarray:
        """Where the model is (0/1) at any band pose: the crop and the band of every mask (learned,
        GrabCut, STUDY_WHITE_PARTS), GrabCut's seeds."""
        est = np.zeros(shape, bool)
        for x in self.band_poses():
            est |= self.label(x, angle, lens, shape, cam=cam) > 0
        return est.astype(np.uint8)

    def seed_label(self, angle: float, lens, shape, cam: str = DEFAULT_CAMERA) -> np.ndarray:
        return self.band_label(angle, lens, shape, cam)

    def prepare(self, img: np.ndarray, angle: float, lens, cam: str = DEFAULT_CAMERA) -> "lf.View":
        """The view (`frame_edge`: its mask's pixels on the image's border, frame_edge_px, those on the
        plate (`plate`) left out as quality() leaves them out of mask_only; GrabCut's mask stops
        GRABCUT_BORDER_PX short of the crop's sides, so the border is that much wider)."""
        view = self._prepare(img, angle, lens, cam)
        keep = self.band(angle, lens, img.shape[:2], cam)
        view = self._plate_dont_care(view if keep is None else self._clip(view, keep), lens)
        learned = frame_key((angle, None, cam)) in getattr(self, "_prob", {})
        pl = getattr(view, "plate", None)
        view.frame_edge = frame_edge_px(view.fg if pl is None else (view.fg > 0) & ~pl, view.offset, img.shape[:2],
                                        FRAME_EDGE_PX + (0 if learned else GRABCUT_BORDER_PX))
        return view

    def plate_px(self, angle: float, lens, shape, offset=(0, 0), cam: str = DEFAULT_CAMERA) -> np.ndarray | None:
        """Where the plate (self.plate) is in an image `shape` cropped at `offset`, `lens` camera a's at
        the image's scale; None without a known outline."""
        if self.plate is None:
            return None
        cv2 = lf._cv2()
        pose = self.cam if cam == DEFAULT_CAMERA else self.cameras[cam][1]
        to_cam = pose.inverse() @ plate_in_rig(self.rig, angle)
        lens = self.lens_of(cam, lens)
        t = np.linspace(0.0, 2 * np.pi, PLATE_SEGMENTS, endpoint=False)
        r, zs = self.plate["radius_mm"], sorted({0.0, self.plate["z_under_mm"]})
        rims = [np.round(project_unfolded(lens, to_cam.apply_to_points(
            np.c_[r * np.cos(t), r * np.sin(t), np.full(len(t), z)])) - offset).astype(np.int32) for z in zs]
        m = np.zeros(shape, np.uint8)
        for rim in rims:
            cv2.fillPoly(m, [rim], 1)
        if len(rims) == 2:                         # the rim's side between its top and bottom edges
            a, b = rims
            for k in range(len(t)):
                cv2.fillConvexPoly(m, np.array([a[k], a[k - 1], b[k - 1], b[k]]), 1)
        return m > 0

    def _plate_dont_care(self, view: "lf.View", lens) -> "lf.View":
        """The view with the plate's don't-care pixels (on the plate, farther than PLATE_PAD_PX from the
        model at the current pose) out of its mask and edge samples; `plate` (on the plate, or None)
        kept for quality(). fg and to_fg stay whole: the model's own points on the plate cost nothing."""
        pl = self.plate_px(view.angle, lens, view.fg.shape, view.offset, view.camera)
        if pl is None or not (pl & (view.fg > 0)).any():
            view.plate = pl
            return view
        cv2 = lf._cv2()
        if PLATE_MARGIN_PX > 0:                    # the rim's calibration / segmentation slack
            k = 2 * PLATE_MARGIN_PX + 1
            pl = cv2.dilate(pl.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))) > 0
        model = (self.label(self.x, view.angle, lens, view.fg.shape, view.offset, view.camera) > 0).astype(np.uint8)
        r = int(round(PLATE_PAD_PX))
        if r > 0:
            model = cv2.dilate(model, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1)))
        free = pl & (model == 0)
        fy, fx = np.nonzero((view.fg > 0) & ~free)
        ey, ex = np.nonzero((view.edges > 0) & ~free)
        out = lf.View(view.angle, view.offset, view.fg, view.edges, view.to_fg,
                      lf._even(np.c_[fx, fy], lf.N_FG), lf._even(np.c_[ex, ey], lf.N_EDGE), view.camera)
        out.plate = pl
        return out

    def _clip(self, view: "lf.View", keep: np.ndarray) -> "lf.View":
        """fg and edges only inside keep; outside it every model point is free (no pull either way)."""
        cv2 = lf._cv2()
        u0, v0 = view.offset
        k = keep[v0:v0 + view.fg.shape[0], u0:u0 + view.fg.shape[1]]
        fg, e = view.fg & k, view.edges & k
        to_fg = np.minimum(cv2.distanceTransform(1 - fg, cv2.DIST_L2, 3), lf.CAP_PX).astype(np.float32)
        to_fg[~k] = 0.0
        fy, fx = np.nonzero(fg)
        ey, ex = np.nonzero(e)
        return lf.View(view.angle, view.offset, fg, e, to_fg,
                       lf._even(np.c_[fx, fy], lf.N_FG), lf._even(np.c_[ex, ey], lf.N_EDGE), view.camera)

    def _prepare(self, img: np.ndarray, angle: float, lens, cam: str = DEFAULT_CAMERA) -> "lf.View":
        prob = getattr(self, "_prob", {}).get(frame_key((angle, None, cam)))
        if prob is not None:
            return self._prepare_learned(img, angle, lens, prob, cam)
        cv2 = lf._cv2()
        cv2.setRNGSeed(grabcut_seed(angle, cam))     # GrabCut's k-means: the view's own, not the process's history
        if WHITE is None:
            return super().prepare(img, angle, lens, cam)
        h, w = img.shape[:2]
        est = self.band_label(angle, lens, (h, w), cam)
        ys, xs = np.nonzero(est)
        if not len(xs):
            raise ValueError("the hand model is outside the image at this angle")
        R = lf.ROI_PX
        u0, v0 = max(xs.min() - R, 0), max(ys.min() - R, 0)
        u1, v1 = min(xs.max() + R + 1, w), min(ys.max() + R + 1, h)
        crop = img[v0:v1, u0:u1]
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        lab = cv2.cvtColor(crop, cv2.COLOR_BGR2LAB).astype(np.float32)
        white = (lab[..., 0] * (100 / 255) > WHITE[0]) & (lab[..., 2] - 128 < WHITE[1])
        model = (est[v0:v1, u0:u1] > 0).astype(np.uint8)
        near = cv2.dilate(model, np.ones((2 * R - 9, 2 * R - 9), np.uint8)) > 0
        white &= near
        seed = np.full(model.shape, cv2.GC_PR_BGD, np.uint8)
        seed[cv2.dilate(model, np.ones((5, 5), np.uint8)) > 0] = cv2.GC_PR_FGD
        seed[~near] = cv2.GC_BGD
        seed[:3, :] = seed[-3:, :] = cv2.GC_BGD
        seed[:, :3] = seed[:, -3:] = cv2.GC_BGD
        seed[white] = cv2.GC_FGD
        try:
            cv2.grabCut(crop, seed, None, np.zeros((1, 65)), np.zeros((1, 65)), 3, cv2.GC_INIT_WITH_MASK)
            fg = ((seed == cv2.GC_FGD) | (seed == cv2.GC_PR_FGD)).astype(np.uint8)
        except cv2.error:
            fg = model | white.astype(np.uint8)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        e = (cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 30, 90) > 0).astype(np.uint8)
        e &= cv2.dilate(fg, np.ones((5, 5), np.uint8))
        to_fg = np.minimum(cv2.distanceTransform(1 - fg, cv2.DIST_L2, 3), lf.CAP_PX).astype(np.float32)
        fy, fx = np.nonzero(fg)
        ey, ex = np.nonzero(e)
        return lf.View(angle, np.array([u0, v0]), fg, e, to_fg,
                       lf._even(np.c_[fx, fy], lf.N_FG), lf._even(np.c_[ex, ey], lf.N_EDGE), cam)

    def _prepare_learned(self, img: np.ndarray, angle: float, lens, prob: np.ndarray,
                         cam: str = DEFAULT_CAMERA) -> "lf.View":
        """prepare() with the learned mask (segment.py, STUDY_SEGMENTER) in GrabCut's place, kept within
        GrabCut's band around the model (at every band pose); crop, edges and samples as in live_fit.prepare."""
        cv2 = lf._cv2()
        h, w = img.shape[:2]
        est = self.band_label(angle, lens, (h, w), cam)
        ys, xs = np.nonzero(est)
        if not len(xs):
            raise ValueError("the hand model is outside the image at this angle")
        R = lf.ROI_PX
        u0, v0 = max(xs.min() - R, 0), max(ys.min() - R, 0)
        u1, v1 = min(xs.max() + R + 1, w), min(ys.max() + R + 1, h)
        gray = cv2.cvtColor(img[v0:v1, u0:u1], cv2.COLOR_BGR2GRAY)
        model = (est[v0:v1, u0:u1] > 0).astype(np.uint8)
        near = cv2.dilate(model, np.ones((2 * R - 9, 2 * R - 9), np.uint8)) > 0
        fg = ((prob[v0:v1, u0:u1] > 0.5) & near).astype(np.uint8)
        fg = cv2.morphologyEx(fg, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        e = (cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 30, 90) > 0).astype(np.uint8)
        e &= cv2.dilate(fg, np.ones((5, 5), np.uint8))
        to_fg = np.minimum(cv2.distanceTransform(1 - fg, cv2.DIST_L2, 3), lf.CAP_PX).astype(np.float32)
        fy, fx = np.nonzero(fg)
        ey, ex = np.nonzero(e)
        return lf.View(angle, np.array([u0, v0]), fg, e, to_fg,
                       lf._even(np.c_[fx, fy], lf.N_FG), lf._even(np.c_[ex, ey], lf.N_EDGE), cam)

    def fit(self, views, free_mount: bool, iters: int = ITERS):
        free = np.arange(self.x.size) if free_mount else np.arange(6, self.x.size)
        lo, hi = np.r_[-lf.BOUND, self.lo][free], np.r_[lf.BOUND, self.hi][free]
        step = np.r_[lf.MOUNT_STEP, np.full(len(self.joints), lf.JOINT_STEP)][free]
        base = self.x.copy()

        def full(y):
            x = base.copy()
            x[free] = y
            return x

        def residual(y):
            x = full(y)
            r = [self.residual_view(x, v, self.lens_s) for v in views]
            return np.concatenate([*r, self._prior(x, sum(len(q) for q in r))])

        f = least_squares(residual, self.x[free], lo, hi, step=step, max_iter=iters)
        self.x = full(f.x)
        std = np.full(self.x.size, np.nan)
        std[free] = f.std * lf.SIGMA_PX / max(f.rms, 1e-6)
        return f, std

    def margins(self, x: np.ndarray, angle: float, cam: str = DEFAULT_CAMERA) -> dict[str, float]:
        """Per link, how far (fit px) its projection stays inside the image (< 0: cut off)."""
        h, w = round(self.lens.size[1] * self.s), self.width
        lens = self.lens_of(cam, self.lens_s)
        out = {}
        for l, T in self.cam_poses(x, angle, cam).items():
            if l in EXEMPT:
                continue
            c = T.apply_to_points(self.cloud[l])
            c = c[c[:, 2] > 1.0]
            if not len(c):
                out[l] = -np.inf
                continue
            uv = lens.project(c)
            out[l] = float(min(uv[:, 0].min(), uv[:, 1].min(), w - 1 - uv[:, 0].max(), h - 1 - uv[:, 1].max()))
        return out

    def cut(self, x: np.ndarray, frames) -> dict:
        """The frames whose hand is not wholly inside the image: frame_key -> [worst link, margin px]."""
        out = {}
        for f in frames:
            a, _, c = frame(f)
            m = self.margins(x, a, c)
            worst = min(m, key=m.get)
            if m[worst] < FULL_MARGIN_PX:
                out[frame_key(f)] = [worst, round(m[worst], 1)]
        return out

    def per_view_rms(self, views) -> list[float]:
        return [round(self._rms(self.x, v, self.lens_s) / self.s, 2) for v in views]

    def solve(self, frames, q0: dict, mount: np.ndarray | None, rounds: int = 2, split: bool = True) -> dict:
        """The pose from its views (`solve_views`), the bad photos left out, not the whole pose. A view
        whose hand runs off the frame (its mask on the image's border: FRAME_EDGE) is left out as soon
        as a round of the solve makes its mask (`off_frame`), before that round's fit. A view whose
        mask the solution does not explain (mask_only over its camera's limit, the rig's
        hand_study.mask_only_max / mask_only_max_camera: a rod, a cable, a shadow in that photo), or
        that runs off the frame there although leaving it out then would have left too few, is
        dropped and the pose solved again without it, at most DROP_PASSES times (a view bad only at the
        new solution goes too). A view whose mask misses the model's fingers (finger_missed over
        FINGER_MISSED_MAX) is never dropped: it shows a wrong solve, which leaving it out would hide;
        the pose is suspect. The pose is kept while every camera of the rig's calibration keeps at least
        the rig's hand_study.min_views_per_camera good views (checked first too: a camera with too few
        photos makes it suspect at once); else, or still with a bad view after the last pass, it is
        suspect (left out of every analysis), saying why. `dropped_views`: the views left out, each with
        its kind and share (frame_edge: its px on the border); `solves`: how often it was solved.
        STUDY_DROP_VIEWS=0: one solve with every view (a suspect view, one off the frame too, makes
        the pose suspect)."""
        frames = self.usable(frames)
        if not DROP_VIEWS:
            return self.solve_views(frames, q0, mount, rounds, split)
        hs = self.rig.hand_study
        need = int(hs.get("min_views_per_camera", MIN_VIEWS_PER_CAMERA))
        cams = sorted(getattr(self, "cameras", None) or {frame(f)[2] for f in frames})
        dropped: list[dict] = []

        def drop(ws):
            for w in ws:
                if view_of(w) not in {view_of(d) for d in dropped}:
                    dropped.append(w)

        out = self.solve_views(frames, q0, mount, rounds, split, edge_need=need)
        drop(out.pop("frame_edge_views", []))
        solves = 1
        out["dropped_views"], out["solves"], out["n_views_all"] = dropped, solves, len(frames)
        left = {c: sum(frame(f)[2] == c for f in frames) for c in cams}
        if min(left.values()) < need:
            out["suspect"] = [*out["suspect"], few_views(left, need)]
            return out
        for _ in range(DROP_PASSES):
            bad = [w for w in suspect(out["quality"], mask_limits(hs)) if w["kind"] in VIEW_KINDS]
            if not bad:
                break
            gone = {view_of(w) for w in dropped + bad}
            keep = [f for f in frames if (round(frame(f)[0], 1), frame(f)[2]) not in gone]
            left = {c: sum(frame(f)[2] == c for f in keep) for c in cams}
            drop(bad)
            if min(left.values()) < need:
                out["suspect"] = [*out["suspect"], few_views(left, need, dropped)]
                break
            out = self.solve_views(keep, q0, mount, rounds, split, edge_need=need)
            drop(out.pop("frame_edge_views", []))
            solves += 1
        out["dropped_views"] = dropped
        out["solves"] = solves
        out["n_views_all"] = len(frames)
        return out

    def off_frame(self, frames, views, need: int) -> tuple[list, list, list[dict]]:
        """`frames` and their `views` without those whose hand runs off the frame (FRAME_EDGE: at least
        FRAME_EDGE_MIN_PX of the mask on the image's border), and those views' `frame_edge` entries (as
        suspect() makes them). None left out when that would leave a camera of the rig's calibration
        under `need` views: the solve finds them at its solution, and the pose has too few views."""
        off = [_frame_edge({"angle": round(float(v.angle), 1), "frame_edge": getattr(v, "frame_edge", 0),
                            **({"camera": v.camera} if v.camera != DEFAULT_CAMERA else {})}) for v in views]
        gone = {view_of(w) for w in off if w}
        if not gone:
            return frames, views, []
        cams = sorted(getattr(self, "cameras", None) or {frame(f)[2] for f in frames})
        keep = [f for f in frames if (round(frame(f)[0], 1), frame(f)[2]) not in gone]
        if min(sum(frame(f)[2] == c for f in keep) for c in cams) < need:
            return frames, views, []
        return keep, [v for v in views if (round(float(v.angle), 1), v.camera) not in gone], [w for w in off if w]

    def solve_views(self, frames, q0: dict, mount: np.ndarray | None, rounds: int = 2, split: bool = True,
                    edge_need: int | None = None) -> dict:
        """One solve of the views `frames`. mount None: solve it too (a baseline). Two rounds: the
        segmentation is re-seeded from the first round's pose, with the start pose (band_poses).
        edge_need: views whose hand runs off the frame are left out (`off_frame`, keeping `edge_need` a
        camera), listed as `frame_edge_views` (FULL_ONLY: the last solve's, those its fit left out).
        FULL_ONLY: only the views showing the whole hand (checked at the start pose, then again at the
        solution, re-solved once if that changes the set); fewer than MIN_FULL_VIEWS left: the pose is
        suspect."""
        if not FULL_ONLY:
            return self._solve(frames, q0, mount, rounds, split, edge_need)
        x0 = np.r_[np.zeros(6) if mount is None else mount,
                   np.clip([float(q0.get(j, 0.0)) for j in self.joints], self.lo, self.hi)]
        cut = self.cut(x0, frames)
        use = [f for f in frames if frame_key(f) not in cut] if len(frames) - len(cut) >= MIN_FULL_VIEWS else frames
        out = self._solve(use, q0, mount, rounds, split, edge_need)
        for _ in range(2):
            cut = self.cut(self.x, frames)
            now = [f for f in frames if frame_key(f) not in cut]
            if [frame_key(f) for f in now] == [frame_key(f) for f in use] or len(now) < MIN_FULL_VIEWS:
                break
            use = now
            out = self._solve(use, q0, mount, rounds, split, edge_need)
        out["cut_views"] = {key_name(k): v for k, v in cut.items()}
        out["n_views_all"] = len(frames)
        full = [frame_key(f) for f in frames if frame_key(f) not in cut]
        if len(full) < MIN_FULL_VIEWS:
            out["suspect"] = [*out["suspect"], {"kind": "full_views", "views": len(full),
                                                "text": f"only {len(full)} views show the whole hand"}]
        elif [frame_key(f) for f in use] != full:
            out["suspect"] = [*out["suspect"], {"kind": "unsettled", "text": "the full-view set did not settle"}]
        return out

    def _solve(self, frames, q0: dict, mount: np.ndarray | None, rounds: int = 2, split: bool = True,
               edge_need: int | None = None) -> dict:
        try:
            return self._solve_from(frames, q0, mount, rounds, split, edge_need)
        finally:
            self.x_assumed = None

    def _solve_from(self, frames, q0: dict, mount: np.ndarray | None, rounds: int, split: bool,
                    edge_need: int | None) -> dict:
        t0 = time.perf_counter()
        self.weigh("area" if mount is None else WEIGHTS)
        self.x = np.r_[np.zeros(6) if mount is None else mount,
                       np.clip([float(q0.get(j, 0.0)) for j in self.joints], self.lo, self.hi)]
        x_start = self.x.copy()
        self.x_assumed = x_start.copy()
        edge: list[dict] = []
        for r in range(rounds):
            views = self.views_of(frames)
            # each round's masks: round 1's drawn round the start pose, round 2's round the start pose
            # and round 1's solution together (band_poses), so a view off the frame is found in either
            if edge_need is not None and FRAME_EDGE:
                frames, views, off = self.off_frame(frames, views, edge_need)
                edge += off
            self.search(views, self.lens_s)
            f, std = self.fit(views, free_mount=mount is None)
        rms = self.per_view_rms(views)
        self.last_views = views
        quality = self.quality(views)
        cams = [frame(f)[2] for f in frames]
        out = {"x": self.x.tolist(), "joints": dict(zip(self.joints, self.x[6:].round(3).tolist())),
               "std": dict(zip(self.joints, np.nan_to_num(std[6:], nan=-1).round(3).tolist())),
               "mount": self.x[:6].round(3).tolist(), "mount_std": np.nan_to_num(std[:6], nan=-1).round(3).tolist(),
               "spread": {k: round(v, 1) for k, v in self.spread.items()},
               "rms_px": float(np.mean(rms)), "view_rms_px": rms, "angles": [frame(f)[0] for f in frames],
               **({"cameras": cams} if set(cams) != {DEFAULT_CAMERA} else {}),
               "quality": quality, "suspect": suspect(quality, mask_limits(self.rig.hand_study)),
               "obs": self.observability([frame(f)[0] for f in frames], self.lens_s,
                                         (round(self.lens.size[1] * self.s), self.width), cams).max(0).round(3).tolist()}
        if split and len(frames) >= 4:
            halves = {}
            x_full = self.x.copy()
            for name, sub in (("even", frames[0::2]), ("odd", frames[1::2])):
                self.x = np.r_[x_full[:6], x_start[6:]]
                self.x_assumed = self.x.copy()
                vs = self.views_of(sub)
                self.search(vs, self.lens_s)
                self.fit(vs, free_mount=False)
                halves[name] = dict(zip(self.joints, self.x[6:].round(3).tolist()))
            self.x = x_full
            out["split"] = halves
        out["solve_s"] = round(time.perf_counter() - t0, 1)
        if segment.name() != "grabcut":
            out["segmenter"] = segment.name()
        if PLAIN_SEGMENT:
            out["plain_segment"] = True
        if SEGMENT_CROP:
            out["segment_crop"] = True
        out["weights"] = self.mode + (f" -{','.join(DROP_LINKS)}" if DROP_LINKS else "")
        if edge_need is not None:
            out["frame_edge_views"] = edge
        out.update(self.provenance)
        if self.plate_from:
            out["plate_from"] = self.plate_from
        if (model := getattr(self, "model", None)) is not None:       # the side and URDF it fitted
            out.update(side=model.side, urdf=Path(model.urdf).name)
        return out


    def quality(self, views) -> list[dict]:
        """Per view, mask vs. model silhouette at the solution: the share of the mask the model
        does not explain (rods, cables, shadows) and the share of the model's fingers the mask misses.
        With the plate's outline known, mask the model does not explain on the plate is neither: it
        is left out of mask_only (both counts) and reported as `plate` (share of the whole mask). A
        mask on the image's border: its pixels there as `frame_edge` (frame_edge_px; FRAME_EDGE)."""
        out = []
        fingers = {self.ids[l] for l in self.cloud if lf.group_of(l) >= 2}
        for v in views:
            lab = self.label(self.x, v.angle, self.lens_s, v.fg.shape, v.offset, v.camera)
            model, fg = lab > 0, v.fg > 0
            fin = np.isin(lab, list(fingers))
            pl = getattr(v, "plate", None)
            on_plate = fg & ~model & pl if pl is not None else np.zeros_like(fg)
            n = fg.sum() - on_plate.sum()
            out.append({"angle": round(float(v.angle), 1), **({"camera": v.camera} if v.camera != DEFAULT_CAMERA else {}),
                        "mask_only": round(float((fg & ~model & ~on_plate).sum() / max(n, 1)), 3),
                        **({"plate": round(float(on_plate.sum() / max(fg.sum(), 1)), 3)} if pl is not None else {}),
                        "model_only": round(float((model & ~fg).sum() / max(model.sum(), 1)), 3),
                        "finger_missed": round(float((fin & ~fg).sum() / max(fin.sum(), 1)), 3),
                        **({"frame_edge": int(v.frame_edge)} if FRAME_EDGE and getattr(v, "frame_edge", 0) else {})})
        return out

    def save_views(self, path: Path) -> None:
        v = self.last_views
        cams = {"camera": [x.camera for x in v]} if any(x.camera != DEFAULT_CAMERA for x in v) else {}
        np.savez_compressed(path, angle=[x.angle for x in v], offset=np.array([x.offset for x in v]), **cams,
                            **{f"fg{k}": x.fg.astype(bool) for k, x in enumerate(v)},
                            **{f"edges{k}": x.edges.astype(bool) for k, x in enumerate(v)})


MASK_ONLY_MAX = HAND_STUDY_DEFAULTS["mask_only_max"]     # the rig's config.yaml hand_study.mask_only_max
FINGER_MISSED_MAX = 0.25
DROP_VIEWS = os.environ.get("STUDY_DROP_VIEWS", "1") != "0"
DROP_PASSES = 2                 # re-solves without the bad views (resolve_pc's: then still bad = suspect)
MIN_VIEWS_PER_CAMERA = HAND_STUDY_DEFAULTS["min_views_per_camera"]
# A photo whose hand runs off the frame (camera A with the wrist bent back at some plate angles, even
# with the camera at its furthest: hand-C / hand-B, 28-30 Nov) is left out of its pose's solve:
# the model's part beyond the image finds no mask there and costs as a miss, so the fit pulls it back
# into the image. Its mask counts as on the frame edge with at least FRAME_EDGE_MIN_PX of its pixels
# within FRAME_EDGE_PX (fit px) of the image's border (fewer: a speck of background, or a fingertip
# grazing the edge). STUDY_FRAME_EDGE=0: such views are kept (the solves as before 30 Nov).
FRAME_EDGE = os.environ.get("STUDY_FRAME_EDGE", "1") != "0"
FRAME_EDGE_PX = 2
FRAME_EDGE_MIN_PX = 10
GRABCUT_BORDER_PX = 3           # live_fit.prepare's GrabCut (and WHITE's) seeds the crop's outer 3 px as background
VIEW_KINDS = ("mask_only", "frame_edge")    # a view left out for it; finger_missed (a wrong solve), full_views, unsettled: the pose suspect
KIND_WORDS = {"mask_only": "mask not hand", "frame_edge": "hand off the frame edge"}


def few_views(left: dict[str, int], need: int, dropped: list[dict] = ()) -> dict:
    """The suspect entry of a pose with a camera under `need` good views (`left`: per camera), with
    what the `dropped` views were left out for (FRAME_EDGE off: the text as before it)."""
    short = ", ".join(f"camera {c} {n}" for c, n in left.items() if n < need)
    kinds = [d.get("kind") for d in dropped]
    why = ", ".join(f"{kinds.count(k)} {KIND_WORDS.get(k, k)}" for k in dict.fromkeys(kinds)) if FRAME_EDGE else ""
    return {"kind": "few_views", "views": left,
            "text": f"too few good views left ({short}; needs {need} a camera)" + (f"; left out: {why}" if why else "")}


def frame_edge_px(fg: np.ndarray, offset, shape, margin: int = FRAME_EDGE_PX) -> int:
    """The pixels of a view's mask `fg` (cropped at `offset` (u, v) from an image of `shape` (h, w))
    within `margin` px of the image's border: none where the crop's side is not at the border."""
    h, w = shape[:2]
    u0, v0 = int(offset[0]), int(offset[1])
    band = np.zeros(fg.shape[:2], bool)
    band[:max(0, margin - v0)] = True
    band[max(0, h - margin - v0):] = True
    band[:, :max(0, margin - u0)] = True
    band[:, max(0, w - margin - u0):] = True
    return int(np.count_nonzero((fg > 0) & band))


def _frame_edge(q: dict) -> dict | None:
    """The suspect entry of a view (quality entry) whose hand runs off the frame, None if it does
    not (or FRAME_EDGE is off)."""
    if not FRAME_EDGE or q.get("frame_edge", 0) < FRAME_EDGE_MIN_PX:
        return None
    return {"kind": "frame_edge", "view": _at(q), "angle": q["angle"], **({"camera": q["camera"]} if q.get("camera") else {}),
            "px": int(q["frame_edge"]), "text": f"{_at(q)}: the hand runs off the frame edge"}


def mask_limits(hand_study: dict) -> dict[str, float]:
    """The mask_only limit of each camera from the rig's hand_study settings: {"*": mask_only_max,
    camera: mask_only_max_camera[camera], ...}."""
    return {"*": float(hand_study["mask_only_max"]),
            **{c: float(v) for c, v in (hand_study.get("mask_only_max_camera") or {}).items()}}


def limit_of(limits, camera: str) -> float:
    """A camera's mask_only limit: `limits` a number (every camera) or mask_limits' dict."""
    if isinstance(limits, dict):
        return float(limits.get(camera, limits.get("*", MASK_ONLY_MAX)))
    return float(limits)


def view_of(w: dict) -> tuple[float, str]:
    """A suspect entry's view as (angle to 0.1°, camera)."""
    return round(float(w["angle"]), 1), w.get("camera") or DEFAULT_CAMERA


def _at(q: dict) -> str:
    return f"{q['angle']:.0f}°" + (f" (camera {q['camera']})" if q.get("camera") else "")


def suspect(quality: list[dict], mask_only_max=None) -> list[dict]:
    """Why the masks of a pose are not to be trusted (empty: fine), each {kind, view, angle, camera,
    share, text}: kind "mask_only" (the view's mask more than its camera's limit not hand;
    `mask_only_max` a number for every camera or mask_limits' dict, default the rig config's
    defaults), "finger_missed" (the mask misses more than FINGER_MISSED_MAX of the fingers) or
    "frame_edge" (the hand runs off the frame: px in share's place; FRAME_EDGE). The pose's solve adds
    "full_views", "unsettled" and "few_views" ({kind, text}). analysis.suspect_texts reads them (and
    an older est.json's texts)."""
    limits = mask_limits(HAND_STUDY_DEFAULTS) if mask_only_max is None else mask_only_max
    why = []
    for q in quality:
        cam = q.get("camera") or DEFAULT_CAMERA
        at = {"view": _at(q), "angle": q["angle"], **({"camera": q["camera"]} if q.get("camera") else {})}
        if q["mask_only"] > limit_of(limits, cam):
            why.append({"kind": "mask_only", **at, "share": q["mask_only"],
                        "text": f"{_at(q)}: {q['mask_only']:.0%} of the mask not hand (rods, cables, the plate, shadow?)"})
        if q["finger_missed"] > FINGER_MISSED_MAX:
            why.append({"kind": "finger_missed", **at, "share": q["finger_missed"],
                        "text": f"{_at(q)}: mask misses {q['finger_missed']:.0%} of the fingers"})
        if edge := _frame_edge(q):
            why.append(edge)
    return why


def load_frames(cfg_dir: Path, stops: list[float] | None = None, cameras: list[str] | None = None) -> list[tuple]:
    """(angle, image) per view of camera "a", (angle, image, camera) of any other (meta.json `camera`).
    cameras: only these (default: all; the fit skips cameras it has no calibration for)."""
    cv2 = lf._cv2()
    meta = json.loads((cfg_dir / "meta.json").read_text())
    views = sorted(meta["views"], key=lambda v: (v["stop"], v.get("camera", DEFAULT_CAMERA) != DEFAULT_CAMERA,
                                                 v.get("camera", DEFAULT_CAMERA)))
    if stops is not None:
        views = [v for v in views if v["stop"] in stops]
    if cameras is not None:
        views = [v for v in views if v.get("camera", DEFAULT_CAMERA) in cameras]
    return [(float(v["angle"]), cv2.imread(str(cfg_dir / v["file"])),
             *([v["camera"]] if v.get("camera", DEFAULT_CAMERA) != DEFAULT_CAMERA else [])) for v in views]
