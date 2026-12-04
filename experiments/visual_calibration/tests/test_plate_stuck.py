"""A plate target the plate cannot reach (hand_study.hw.Turntable.move, ask_operator): counted per
target across the step ladder and the step retries; under the console's run, at hw.STUCK_AFTER the
run pauses for the operator, hand and plate holding where it gave up, within the hold's time limit
and the heat rules; Try again goes on where it paused (run_hand.resume), Stop kills the run (orca_ui).
2026-11-28: the plate kept stopping at 179.0° on the way to 180° and the run retried silently for
20 min, the torque off after every try."""
import json

import numpy as np
import pytest

from hand_study import hw, paths, run_hand
from visual_calibration.rig_config import RigConfig

SHORT = ('/visual-calibration/turntable/move: 409 {"detail":"the plate did not get below 180° on the way down '
         '(at 179.0°, wanted 179.0° or less): blocked?"}')


@pytest.fixture(autouse=True)
def fresh(monkeypatch):
    """Every test starts with no target counted and no operator to ask."""
    monkeypatch.setattr(hw, "PLATE_MISSES", {})
    monkeypatch.setattr(hw, "PAUSE", None)


class StuckPlate:
    """orca-ui's turntable endpoints with a plate that stops short of 180° (179.03°, a cable pulling
    it) while `stuck`: the move refused as orca-ui refuses it, the torque released."""

    def __init__(self, angle=170.0):
        self.tt, self.calls, self.angle, self.torque, self.stuck = hw.TT, [], angle, False, True
        self.refuse = None                     # a held move refused with this text (the plate hot, E-STOP)

    def __call__(self, path, body=None, timeout=120.0):
        self.calls.append((path, body))
        if path == self.tt + "/move":
            if self.refuse:
                raise hw.ApiError(f'{path}: 409 {{"detail":"{self.refuse}"}}')
            if self.stuck and body["angle"] >= 179.5:
                self.angle, self.torque = 179.03, False
                raise hw.ApiError(SHORT)
            self.angle, self.torque = body["angle"], body.get("hold") is True
        elif path == self.tt + "/torque-off":
            self.torque = False
        return {"angle": self.angle, "torque": self.torque, "busy": False}

    def moves(self) -> list[dict]:
        return [b for p, b in self.calls if p == self.tt + "/move"]

    def offs(self) -> int:
        return sum(p == self.tt + "/torque-off" for p, _ in self.calls)


class Hand:
    """The run's hand as the pause sees it: its pose held (target), its hottest motor, its torque."""

    def __init__(self, *a):
        self.target, self.temp, self.on, self.calls = {"index_mcp": 30.0}, 40.0, True, []

    def torque(self, on):
        self.calls.append(on)
        self.on, self.target = on, ({} if on else None)

    def hottest(self):
        return self.temp

    def status(self):
        return {"torque_enabled": self.on}


class Clock:
    """time.time and time.sleep of the run: a sleep moves the clock on and lets the operator act."""

    def __init__(self, monkeypatch, hook=None):
        self.t, self.hook = 1000.0, hook
        monkeypatch.setattr(hw.time, "time", lambda: self.t)
        monkeypatch.setattr(hw.time, "sleep", self.sleep)

    def sleep(self, s):
        self.t += s
        if self.hook:
            self.hook(self)


def operator(pause, after_s, then=None):
    """The operator at the console: Try again `after_s` into a pause (`then()` first: the cable freed)."""
    seen = []

    def hook(clock):
        if not pause.paused.exists():
            return
        ev = json.loads(pause.paused.read_text())
        seen.append(ev)
        if clock.t - ev["since"] >= after_s and not pause.resume.exists():
            if then:
                then()
            pause.resume.write_text(json.dumps({"id": ev["id"], "t": clock.t}))
    return hook, seen


def setup(monkeypatch, tmp_path, after_s=30.0, free=True):
    console = StuckPlate()
    monkeypatch.setattr(hw, "call", console)
    ended = []
    pause = hw.Pause(tmp_path, "t", on_end=ended.append)
    monkeypatch.setattr(hw, "PAUSE", pause)
    hook, seen = operator(pause, after_s, then=(lambda: setattr(console, "stuck", False)) if free else None)
    clock = Clock(monkeypatch, hook)
    plate = hw.Turntable()
    plate.hand = hand = Hand()
    return console, pause, plate, hand, clock, seen, ended


def test_the_count_of_a_target_goes_on_across_the_ladder_and_the_step_retries(monkeypatch, tmp_path):
    """Not the console's run (no operator): the ladder as before, a warning at STUCK_AFTER, the count
    kept across calls (night.py's step retry) until the target is reached."""
    console = StuckPlate()
    monkeypatch.setattr(hw, "call", console)
    Clock(monkeypatch)
    said = []
    with pytest.raises(hw.ApiError, match="kept failing near 179.03 on the way to 180"):
        hw.Turntable().move(180.0, log=said.append)
    assert hw.PLATE_MISSES[180.0] == 3 and console.offs() == 3
    assert [m["angle"] for m in console.moves()] == [180.0, 180.0, 180.0]         # steps 15, 5, 2.5 from 170
    assert sum("WARNING: the plate can't reach 180° (stops at 179.0°)" in s for s in said) == 2
    with pytest.raises(hw.ApiError):
        hw.Turntable().move(180.0, log=said.append)                              # the step retried: 6, not 3
    assert hw.PLATE_MISSES[180.0] == 6
    console.stuck = False
    hw.Turntable().move(180.0, log=said.append)
    assert 180.0 not in hw.PLATE_MISSES                                           # reached: counted from 0 again
    console.angle, console.refuse = 170.0, "the turntable is busy"                # not a plate falling short
    with pytest.raises(hw.ApiError):
        hw.Turntable().move(180.0, log=said.append)
    assert 180.0 not in hw.PLATE_MISSES


def test_a_plate_that_stops_short_pauses_the_run_holding_hand_and_plate(monkeypatch, tmp_path):
    """The second try at 180° falls short: the run pauses (night/<tag>.paused.json), the plate held
    at 179.0° (its hold renewed under orca-ui's 20 s lease), the hand's torque left on; Try again goes
    on down the ladder where it paused, the count back at 0, the pause's files gone, its record kept."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=30.0)
    said = []
    assert plate.move(180.0, log=said.append)["angle"] == 180.0
    ev = seen[0]
    assert (ev["kind"], ev["target"], ev["at"], ev["tries"], ev["plate_held"], ev["hand_held"], ev["let_go"]) == \
        ("plate_stuck", 180.0, 179.0, 2, True, True, None)
    assert ev["hold_s"] == hw.STUCK_HOLD_S and "blocked?" in ev["error"]
    held = [m for m in console.moves() if m["angle"] == 179.03]
    assert len(held) >= 4 and all(m["hold"] is True and m["approach_up"] is False for m in held)   # 0, 8, 16, 24 s
    assert console.offs() == 1, "only after the first try: the pause keeps the torque on"
    assert hand.calls == [] and hand.target is not None                          # the hand never let go
    assert console.moves()[-1]["angle"] == 180.0 and console.torque               # then 2.5° steps: reached
    assert 180.0 not in hw.PLATE_MISSES
    assert not pause.paused.exists() and not pause.resume.exists()
    assert ended[0]["how"] == "resumed" and ended[0]["paused_s"] >= 30.0 and ended[0]["target"] == 180.0
    warning = next(s for s in said if s.startswith("WARNING"))
    assert "can't reach 180° (stops at 179.0°) after 2 tries" in warning and "cables" in warning
    assert any(s.startswith("plate: Try again after") for s in said)


def test_try_again_counts_the_target_from_zero_and_a_step_retry_counts_on(monkeypatch, tmp_path):
    """A try that fell short, then the step ended some other way (night.py retries the step): the
    retried step's first short try is the second, and pauses. Try again (the cable not freed): from 0
    again, so the second pause comes two tries later; nobody answers that one."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=5.0, free=False)
    real, answered = clock.hook, []

    def once(c):                                                                  # only the first pause
        if pause.paused.exists():
            pid = json.loads(pause.paused.read_text())["id"]
            answered[:] = answered or [pid]
            if pid == answered[0]:
                real(c)
    clock.hook = once
    hw.PLATE_MISSES[180.0] = 1                                                    # the step before it
    with pytest.raises(hw.Abort, match="nobody answered"):
        plate.move(180.0, log=lambda s: None)
    assert [e["tries"] for e in ended] == [2, 2] and [e["how"] for e in ended] == ["resumed", "no answer"]
    assert [m["angle"] for m in console.moves()].count(180.0) == 3                # 1 try, Try again, 2 tries
    assert console.offs() >= 2


def test_the_hold_lets_go_after_its_time_limit_and_the_pose_is_taken_again(monkeypatch, tmp_path):
    """Held STUCK_HOLD_S: hand and plate torque off, said on the console; the run still waits for the
    operator; Try again then takes the pose again from its start (Reshoot), the hand let go meanwhile."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=hw.STUCK_HOLD_S + 120)
    said = []
    with pytest.raises(hw.Reshoot, match="held 10 min"):
        plate.move(180.0, log=said.append)
    assert hw.PLATE_MISSES[180.0] == 0, "Try again counts the target from 0, the pose taken again or not"
    assert hand.calls == [False] and hand.target is None and not console.torque
    gone = [e for e in seen if e["let_go"]]
    assert gone and gone[0]["let_go"] == "held 10 min" and not gone[0]["plate_held"] and not gone[0]["hand_held"]
    renewals = [m for m in console.moves() if m["angle"] == 179.03]
    assert 70 <= len(renewals) <= 80                                              # every 8 s, only while held
    assert any("held 10 min: torque off (hand and plate)" in s for s in said)
    assert ended[0]["how"] == "resumed" and ended[0]["let_go"] == "held 10 min"


def test_a_hot_hand_is_let_go_a_hot_plate_alone_is_let_go_alone(monkeypatch, tmp_path):
    """The run's heat rule (PAUSE_TEMP_C) on the hand: both let go. orca-ui refusing the plate's held
    move hot (MAX_HOLD_TEMP_C): the plate let go, the hand still holding, no pose taken again."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=60.0)
    real = clock.hook

    let_go = []

    def hook(c):
        if c.t - 1000.0 > 20 and not let_go:
            hand.temp = hw.PAUSE_TEMP_C + 1
            if not hand.on:
                let_go.append(c.t)
        elif let_go:                                                              # cooling, torque off: 1 °C a minute
            hand.temp = hw.PAUSE_TEMP_C + 1 - (c.t - let_go[0]) / 60.0
        real(c)
    clock.hook = hook
    said = []
    with pytest.raises(hw.Reshoot, match="the hand's motors reached 61 °C"):
        plate.move(180.0, log=said.append)
    assert hand.calls == [False] and not console.torque
    assert hand.temp <= hw.COOL_TO_C and any("the hand cooled to 45 °C" in s for s in said), \
        "the run's own rule: cooled to COOL_TO_C before the pose is taken again"

    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=60.0)
    real = clock.hook

    def hot_plate(c):
        if c.t - 1000.0 > 20 and console.stuck:
            console.refuse = "turntable motor at 61 °C: let it cool"
        real(c)
        if not console.stuck:
            console.refuse = None
    clock.hook = hot_plate
    assert plate.move(180.0, log=lambda s: None)["angle"] == 180.0
    assert hand.calls == [] and any(e["let_go"] == "the plate motor is hot" and e["hand_held"] for e in seen)


def test_e_stop_or_nobody_answering_ends_the_pause_with_everything_let_go(monkeypatch, tmp_path):
    """E-STOP kills the console's run; one seen by the pause (its held move refused) stops it too.
    Nobody answered in STUCK_WAIT_S: the run stops, saying what to check."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=1e9)
    real = clock.hook

    def estop(c):
        if c.t - 1000.0 > 20:
            console.refuse = "E-STOP is active: the plate stays still"
        real(c)
    clock.hook = estop
    with pytest.raises(hw.Abort, match="E-STOP during the plate's pause"):
        plate.move(180.0, log=lambda s: None)
    assert hand.calls == [False] and not pause.paused.exists() and ended[0]["how"] == "ended"

    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=1e9)
    with pytest.raises(hw.Abort, match="nobody answered the pause in 120 min"):
        plate.move(180.0, log=lambda s: None)
    assert ended[0]["how"] == "no answer" and not pause.paused.exists()


def test_the_console_sees_the_pause_and_tries_again_by_its_id(monkeypatch):
    """run_hand.progress shows the pause, run_hand.resume answers it (the console's Try again): only
    the pause it saw, only while there is one; the pauses that ended are counted for the summary."""
    run = paths.new_run(RigConfig.load(), "ser-0001", protocol="night_quick")
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"tag": "t", "steps": []}))
    (run / "night" / "t.state.json").write_text(json.dumps({"state": "running", "done": {},
                                                            "plate_pauses": [{"target": 90.0, "how": "resumed"}]}))
    assert run_hand.progress(run)["paused"] is None and run_hand.progress(run)["plate_pauses"] == 1
    with pytest.raises(LookupError, match="not paused"):
        run_hand.resume(run)
    pause = hw.Pause(run / "night", "t")
    pause.show({"id": "1.000", "kind": "plate_stuck", "target": 180.0, "at": 179.0, "tries": 2})
    p = run_hand.progress(run)["paused"]
    assert (p["target"], p["at"], p["tries"]) == (180.0, 179.0, 2)
    with pytest.raises(LookupError, match="that pause is over"):
        run_hand.resume(run, "0.500")
    assert not pause.answered("1.000")
    assert run_hand.resume(run, "1.000")["id"] == "1.000" and pause.answered("1.000")
    pause.clear()
    assert run_hand.progress(run)["paused"] is None


def test_only_the_console_s_run_pauses_and_a_pause_moves_the_deadline(monkeypatch, tmp_path):
    from hand_study import night
    monkeypatch.setattr(night, "NIGHT", tmp_path)
    for name in ("HEARTBEAT", "FAULTS", "RESILIENT"):
        monkeypatch.setattr(hw, name, getattr(hw, name))
    (tmp_path / "t.json").write_text(json.dumps({"steps": [], "bench": str(tmp_path)}))
    monkeypatch.delenv(paths.CONSOLE_ENV, raising=False)
    night.Night("t", 1.0)
    assert hw.PAUSE is None
    monkeypatch.setenv(paths.CONSOLE_ENV, "1")
    (tmp_path / "t.paused.json").write_text("{}")                                 # left by a killed run
    n = night.Night("t", 1.0)
    assert isinstance(hw.PAUSE, hw.Pause) and hw.PAUSE.paused == tmp_path / "t.paused.json"
    assert not (tmp_path / "t.paused.json").exists()
    before = n.deadline
    hw.PAUSE.on_end({"target": 180.0, "at": 179.0, "tries": 2, "paused_s": 600.0, "how": "resumed", "id": "x"})
    state = json.loads((tmp_path / "t.state.json").read_text())
    assert n.deadline == before + 600.0 and state["deadline"] == n.deadline
    assert state["plate_pauses"] == [{"id": "x", "target": 180.0, "at": 179.0, "tries": 2, "since": None, "ended": None,
                                      "paused_s": 600.0, "how": "resumed", "let_go": None}]
    hw.PAUSE.on_start({"id": "y", "target": 90.0, "at": 88.5, "tries": 2, "since": 5.0})         # a Stop may follow
    state = json.loads((tmp_path / "t.state.json").read_text())
    assert [p["how"] for p in state["plate_pauses"]] == ["resumed", "paused"] and n.deadline == before + 600.0
    hw.PAUSE.on_end({"id": "y", "target": 90.0, "at": 88.5, "tries": 2, "paused_s": 60.0, "how": "resumed"})
    state = json.loads((tmp_path / "t.state.json").read_text())
    assert [p["how"] for p in state["plate_pauses"]] == ["resumed", "resumed"] and n.deadline == before + 660.0


# ---- the mock turntable (visual_calibration.turntable on the mock Dynamixel) behind a console

class MockConsole:
    """orca-ui's turntable endpoints over the real driver on the mock motor: its refusals as orca-ui
    answers them (409 with the driver's text)."""

    def __init__(self):
        from visual_calibration.turntable import Turntable
        self.t = Turntable.open(RigConfig.load().raw["turntable"], mock=True)
        self.t.home()
        self.calls = []

    def __call__(self, path, body=None, timeout=120.0):
        from visual_calibration.turntable import TurntableError
        self.calls.append((path, body))
        if path == hw.TT + "/move":
            try:
                self.t.move(body["angle"], body.get("settle_s") or 0.0, hold=body.get("hold"),
                            speed_deg_s=body.get("speed_deg_s"), approach_up=body.get("approach_up", True))
            except TurntableError as e:
                raise hw.ApiError(f"{path}: 409 {json.dumps({'detail': str(e)}, ensure_ascii=False)}") from None   # as orca-ui sends it
        elif path == hw.TT + "/torque-off":
            self.t.release()
        return self.t.state().as_dict()


def test_the_mock_plate_stopping_short_on_its_way_down_pauses_and_goes_on(monkeypatch, tmp_path):
    """The mock motor stopped at 179.5° on its way down to 180° (its low point under it, as orca-ui's
    every move ends turning up): short of what the dip accepts (LOW_ENOUGH_DEG below the target) on
    its first dip and on its deeper one, so the driver's own refusal pauses the run, the plate held
    there; the cable freed and Try again, it reaches 180°."""
    from visual_calibration import turntable as tt
    monkeypatch.setattr(tt, "LOW_WAIT_S", 0.05)
    monkeypatch.setattr(tt, "TICK_S", 0.001)
    console = MockConsole()
    monkeypatch.setattr(hw, "call", console)
    t = console.t
    t.move(190.0)
    free = t.client._min_pos
    stop = 180.0 - tt.LOW_ENOUGH_DEG + 0.3                                    # 179.5°: not low enough for a dip
    t.client._min_pos = t.zero + np.radians(stop)                             # a cable: no lower than that
    dips, dip = [], t._dip
    monkeypatch.setattr(t, "_dip", lambda angle, low, speed: dips.append(low) or dip(angle, low, speed))
    ended = []
    pause = hw.Pause(tmp_path, "t", on_end=ended.append)
    monkeypatch.setattr(hw, "PAUSE", pause)
    hook, seen = operator(pause, 20.0, then=lambda: setattr(t.client, "_min_pos", free))
    Clock(monkeypatch, hook)
    plate = hw.Turntable()
    said = []
    assert abs(plate.move(180.0, log=said.append)["angle"] - 180.0) < 0.1
    ev = seen[0]
    assert ev["target"] == 180.0 and abs(ev["at"] - stop) < 0.15 and ev["tries"] == 2 and ev["plate_held"]
    assert f"{stop:.1f}" in next(s for s in said if s.startswith("WARNING"))
    assert dips[:2] == [180.0 - tt.OVERSHOOT_DEG, 180.0 - 2 * tt.OVERSHOOT_DEG], "the dip, then the deeper one"
    assert "did not get below 180°" in ev["error"] and any(r in ev["error"] for r in hw.REACH)
    held = [b for p, b in console.calls if p == hw.TT + "/move" and b.get("settle_s") == 0.0 and abs(b["angle"] - stop) < 0.15]
    assert held and all(b["hold"] for b in held)
    assert ended[0]["how"] == "resumed" and 180.0 not in hw.PLATE_MISSES


def test_a_pose_whose_hand_was_let_go_is_taken_again_whole(monkeypatch, tmp_path):
    """hand_study.collect: the pause outlasted its hold (hand let go): Try again takes the pose from
    its start, its photos so far dropped; no pose lost, none taken twice."""
    from hand_study import collect
    console = StuckPlate(angle=0.0)
    monkeypatch.setattr(hw, "call", console)
    monkeypatch.setattr(collect, "call", console)
    pause = hw.Pause(tmp_path, "t")
    monkeypatch.setattr(hw, "PAUSE", pause)
    hook, seen = operator(pause, hw.STUCK_HOLD_S + 30, then=lambda: setattr(console, "stuck", False))
    Clock(monkeypatch, hook)
    shots = []

    class Camera:
        names = ["a"]

        def shots(self):
            shots.append(console.angle)
            return {"a": f"{console.angle:g}".encode()}

        def close(self):
            pass

    class RunHand(Hand):
        def guard(self):
            pass

        def move(self, q, speed=30.0):
            self.target = dict(q)

        def sample(self):
            return {"temp_c": [34.0]}
    monkeypatch.setattr(collect, "Camera", Camera)
    monkeypatch.setattr(collect, "Hand", RunHand)
    monkeypatch.setattr(collect, "Stream", lambda: type("S", (), {"close": lambda self: None})())
    monkeypatch.setattr(collect, "SETTLE_S", 0.0)
    monkeypatch.setattr(collect, "PLATE_SETTLE_S", 0.0)
    session = tmp_path / "S01"
    session.mkdir()
    (session / "plan.json").write_text(json.dumps({"angles": [0.0, 180.0], "calibration": "none",
                                                   "configs": [{"id": "c1", "q": {"index_mcp": 30.0}}]}))
    said = []
    collect.run(session, log=said.append)
    meta = json.loads((session / "configs" / "c1" / "meta.json").read_text())
    assert shots == [0.0, 0.0, 180.0] and [v["stop"] for v in meta["views"]] == [0.0, 180.0]
    assert (session / "configs" / "c1" / "v180.jpg").read_bytes() == b"180"
    assert any("the pose is taken again from its start" in s for s in said)


def test_a_plate_released_or_turned_during_the_pause_is_never_driven_back(monkeypatch, tmp_path):
    """The operator turned the plate's torque off (or its lease ran out) and turns it by hand: the
    pause lets it be, the hand still holding; Try again moves it as any move does."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=60.0)
    real = clock.hook

    def release(c):
        if 20 < c.t - 1000.0 < 22:
            console.torque, console.angle = False, 159.0                          # torque off, turned by hand
        real(c)
    clock.hook = release
    assert plate.move(180.0, log=lambda s: None)["angle"] == 180.0
    held = [m for m in console.moves() if m["angle"] == 179.03]
    assert len(held) == 3, "0, 8 and 16 s; none once it was released"
    assert any(e["let_go"] == "the plate's torque went off" and e["hand_held"] for e in seen) and hand.calls == []


def test_a_renewal_refused_in_passing_holds_on_a_lasting_refusal_lets_go_in_a_few_words(monkeypatch, tmp_path):
    """orca-ui's "busy" (a poll held the lock) once: held on, the next renewal holds. Refused twice in
    a row: the plate let go, said without the raw 409."""
    console, pause, plate, hand, clock, seen, ended = setup(monkeypatch, tmp_path, after_s=60.0)
    real, refused = clock.hook, []

    def busy(c):
        t = c.t - 1000.0
        console.refuse = "the turntable is busy" if (20 < t < 26 and not refused) or 40 < t < 58 else None
        if console.refuse and 20 < t < 26:
            refused.append(t)
        real(c)
        if not console.stuck:
            console.refuse = None
    clock.hook = busy
    assert plate.move(180.0, log=lambda s: None)["angle"] == 180.0
    lets = [e["let_go"] for e in seen if e["let_go"]]
    assert lets and lets[0] == "the plate could not be held: the turntable is busy"
    tries = [b for p, b in console.calls if p == console.tt + "/move" and b["angle"] == 179.03]
    assert len(tries) == 7, "0, 8, 16, 24 (busy: held on), 32, 40 and 48 s (busy twice: let go)"
