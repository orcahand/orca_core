"""The torque turned off by the operator (or an E-STOP) during a hand run stays off for the rest of
that run: no progress pose, retry or other automatic step turns it on again (hw.TORQUE_LATCH).

2 Dec 2026, on the rig: the operator pressed torque off as the "index" progress pose began; its
target was refused (409 torque is disabled), and 15.7 s later the next try of the same pose turned
the torque on again by itself and moved the hand. These run the real hw.Hand and night.Night's
progress pose against a stand-in console that answers as orca-ui does."""

import io
import json
import time
import urllib.error

import pytest

from hand_study import hw, night, paths, progress_pose

ROM = {"wrist": (-60.0, 40.0), "thumb_cmc": (-40.0, 30.0), "thumb_abd": (-15.0, 50.0), "thumb_mcp": (-20.0, 95.0),
       "thumb_dip": (-10.0, 100.0), **{f"{f}_{k}": (-20.0, 100.0) for f in ("index", "middle", "ring", "pinky")
                                       for k in ("abd", "mcp", "pip")}}


class Console:
    """orca-ui's hand endpoints as the run uses them. `latches`: the console's own torque latch (an
    operator's torque off refuses the run's enable, orca_ui.hand.service); False: a console without it."""

    def __init__(self, latches: bool = True):
        self.torque, self.latched, self.latches = False, False, latches
        self.calls: list = []
        self.off_at_target: int | None = None      # the operator's torque off as this target arrives

    def operator_off(self):
        self.torque = False
        self.latched = self.latches

    def _answer(self, path, body):
        self.calls.append((path, body))
        if path == "/torque/enable":
            if self.latched and body.get("by") == "run":
                return 409, {"detail": "torque was turned off by the operator at 11:57:34 during the hand run: "
                                       "the run does not turn it on again; press Enable or Try again"}
            self.torque = True
            if body.get("by") != "run":
                self.latched = False
            return 200, {"seed": {j: 0.0 for j in ROM}}
        if path == "/torque/disable":
            self.torque = False
            return 200, {"ok": True}
        if path == "/joints/target":
            n = sum(1 for p, _ in self.calls if p == "/joints/target")
            if self.off_at_target == n:
                self.operator_off()
            if not self.torque:
                return 409, {"detail": "torque is disabled — enable it first"}
            return 200, {"ok": True}
        if path == "/motors/direct":
            return 200, {"motors": [{"id": 1, "joint": "index_mcp", "hw_error": 0, "temp_c": 30.0,
                                     "position": 0.0, "current_ma": 0.0}]}
        if path == "/status":
            return 200, {"torque_enabled": self.torque, "state": "connected"}
        raise AssertionError(f"unexpected call {path}")

    def urlopen(self, req, timeout=None):
        path = req.full_url[len(hw.UI):]
        body = json.loads(req.data) if req.data else {}
        code, out = self._answer(path, body)
        data = json.dumps(out).encode()
        if code != 200:
            raise urllib.error.HTTPError(req.full_url, code, "refused", {}, io.BytesIO(data))
        return io.BytesIO(data)

    def enables(self):
        return [b for p, b in self.calls if p == "/torque/enable"]


@pytest.fixture
def console(monkeypatch):
    c = Console()
    monkeypatch.setattr(hw.urllib.request, "urlopen", c.urlopen)
    monkeypatch.setattr(hw, "TORQUE_LATCH", [None], raising=False)
    monkeypatch.setattr(hw, "RESILIENT", False)
    monkeypatch.setattr(hw, "PLATE_MOVING", [0.0])
    monkeypatch.setattr(hw, "BUS_STUCK", [0.0])
    monkeypatch.setattr(hw, "DEAD", {})
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)
    return c


@pytest.fixture
def run(console, tmp_path, monkeypatch):
    """A measurement's Night at its progress poses, with the real hw.Hand, no files but its state."""
    monkeypatch.setattr(night, "ROM_OF", lambda j: ROM[j])
    monkeypatch.setattr(night, "collect_joints", lambda: list(ROM))
    monkeypatch.setattr(night.time, "sleep", lambda s: None)
    monkeypatch.setenv(paths.CONSOLE_ENV, "1")
    monkeypatch.delenv(progress_pose.THEN_ENV, raising=False)
    n = object.__new__(night.Night)
    n.spec = {"steps": [{"name": "ranges", "kind": "ranges"}, {"name": "accuracy", "kind": "accuracy"}]}
    n.state, n.state_path = {"done": {}}, tmp_path / "t.state.json"
    n.stream = None
    n.pose_stage, n.pose_held, n.unsolved_at_start, n._free = "open", True, None, (lambda q: True)
    n.logged = []
    n.log = n.logged.append
    return n


def _again(n, stage):
    """The next wait tick asks for the stage again (show_progress retries a pose not shown)."""
    n.show_progress(stage)


@pytest.mark.parametrize("latches", [True, False], ids=["console-latches", "older-console"])
def test_a_torque_off_during_a_progress_pose_is_never_undone_by_the_run(run, console, latches):
    """The rig's case: the operator's torque off lands on the pose's first target."""
    console.latches = latches
    console.off_at_target = 1
    run.show_progress("index")
    assert len(console.enables()) == 1 and not console.torque
    assert any("not shown" in line and "torque is disabled" in line for line in run.logged)
    for stage in ("index", "index", "index_middle", "fist"):   # every later wait tick and the run's end
        _again(run, stage)
    assert len(console.enables()) == 1, "the torque was turned on again by the run"
    assert not console.torque
    assert hw.torque_latched() is not None
    assert run.state["torque_off"]["during"] == "progress pose index"
    warned = [line for line in run.logged if line.startswith("WARNING:")]
    assert len(warned) == 1 and "does not turn it on again" in warned[0]


def test_an_operator_torque_off_between_poses_is_refused_by_the_console_and_latched(run, console):
    """Torque already off (the run let go after its last pose) when the operator presses torque off:
    only the console knows; it refuses the run's next enable, and the run never asks again."""
    run.show_progress("index")
    assert [b.get("by") for b in console.enables()] == ["run"] and not console.torque
    targets = len([c for c in console.calls if c[0] == "/joints/target"])
    console.operator_off()
    _again(run, "index_middle")
    _again(run, "index_middle")
    _again(run, "fist")
    assert len(console.enables()) == 2, "asked once, refused, never again"
    assert not console.torque and hw.torque_latched() is not None
    assert len([c for c in console.calls if c[0] == "/joints/target"]) == targets, "no move after the refusal"


def test_every_torque_call_of_the_run_says_it_is_the_run_s(run, console):
    run.show_progress("index")
    assert all(b.get("by") == "run" for p, b in console.calls if p.startswith("/torque/"))


def test_once_latched_whatever_moves_the_hand_stops_and_the_rest_goes_on(run, console):
    hw.latch_torque("E-STOP")
    hand = hw.Hand(None)
    with pytest.raises(hw.Abort, match="does not turn it on again"):
        hand.torque(True)                          # collect, retakes, exercise, cooling, a dead motor's retry
    with pytest.raises(hw.Abort, match="does not turn it on again"):
        run.calibrate({"run": "x-never-archived-" + str(time.time())})
    hand.torque(False)                             # letting go is always allowed
    assert console.enables() == []


def test_the_capture_guard_latches_too(console):
    hand = hw.Hand(None)
    hand.torque(True)
    console.operator_off()
    with pytest.raises(hw.Abort, match="e-stop"):
        hand.guard()
    assert hw.torque_latched() is not None
    with pytest.raises(hw.Abort):
        hand.torque(True)
    assert len(console.enables()) == 1


def test_a_resilient_research_night_keeps_recovering_a_lost_torque(console, monkeypatch):
    """Its torque-loss recovery (orca-ui restarts drop it) is not an operator's torque off."""
    monkeypatch.setattr(hw, "RESILIENT", True)
    hand = hw.Hand(None)
    hand.torque(True)
    console.torque = False
    with pytest.raises(hw.TorqueLost):
        hand.guard()
    assert hw.torque_latched() is None
    hand.torque(True)
    assert console.torque


def test_a_resumed_run_starts_unlatched(tmp_path, monkeypatch):
    """Resuming is the operator's own start (run_hand --resume, the console's Measure)."""
    monkeypatch.setattr(night, "NIGHT", tmp_path)
    monkeypatch.setattr(night, "BENCH", night.BENCH)
    from hand_study import hardstops
    monkeypatch.setattr(hardstops, "RMS_MAX_PX", hardstops.RMS_MAX_PX)
    for name in ("MOTORS", "TRACK_MA", "RESILIENT", "HEARTBEAT", "FAULTS", "PAUSE"):
        monkeypatch.setattr(hw, name, getattr(hw, name))
    monkeypatch.delenv(paths.CONSOLE_ENV, raising=False)
    monkeypatch.setattr(hw, "TORQUE_LATCH", [{"why": "before", "at": 0.0}], raising=False)
    (tmp_path / "t.json").write_text(json.dumps({"steps": []}))
    (tmp_path / "t.state.json").write_text(json.dumps({"tag": "t", "started": time.time(), "done": {},
                                                       "errors": [], "torque_off": {"why": "before"}}))
    n = night.Night("t", 1.0)
    assert hw.torque_latched() is None and "torque_off" not in n.state
