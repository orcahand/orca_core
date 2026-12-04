"""The hand shows a hand run's progress while the run waits on the computer (hand_study.progress_pose):
index once the measurement's photos are done, index and middle once half of the poses then left to
solve are solved, index, middle and ring while the camera check is solved, a fist at the end (index
and middle when another run follows). Posed with torque, then let go."""

import json
from pathlib import Path

import pytest

from hand_study import hw, night, paths, progress_pose

from hand_study.configs import ROM as ROM_REAL

ROM = {"wrist": (-60.0, 40.0), "thumb_cmc": (-40.0, 30.0), "thumb_abd": (-15.0, 50.0), "thumb_mcp": (-20.0, 95.0),
       "thumb_dip": (-10.0, 100.0), **{f"{f}_{k}": (-20.0, 100.0) for f in ("index", "middle", "ring", "pinky")
                                       for k in ("abd", "mcp", "pip")}}


class FakeHand:
    """hw.Hand's surface the progress pose uses: every call recorded."""
    calls: list = []
    hot = 30.0

    seed: dict = {}
    error = 0

    def __init__(self, stream=None):
        self.target = None

    def hottest(self):
        return FakeHand.hot

    def motors(self):
        return {"motors": [{"joint": "index_mcp", "hw_error": FakeHand.error}]}

    def torque(self, on):
        FakeHand.calls.append(("torque", on))
        self.target = {j: FakeHand.seed.get(j, 0.0) for j in ROM} if on else None

    def move(self, goal, speed=None):
        FakeHand.calls.append(("move", dict(goal), speed))
        self.target = {**self.target, **goal}


def folded(goal):
    return {j for j, v in goal.items() if v > 1.0}


@pytest.fixture
def run(tmp_path, monkeypatch):
    """A Night for a measurement (its blocks and steps), without its files or a console."""
    FakeHand.calls, FakeHand.hot, FakeHand.seed, FakeHand.error = [], 30.0, {}, 0
    monkeypatch.setattr(night, "Hand", FakeHand)
    monkeypatch.setattr(night, "ROM_OF", lambda j: ROM.get(j, (-20.0, 100.0)))
    monkeypatch.setattr(night, "collect_joints", lambda: list(ROM))
    monkeypatch.setattr(night.time, "sleep", lambda s: None)
    monkeypatch.setenv(paths.CONSOLE_ENV, "1")
    monkeypatch.delenv(progress_pose.THEN_ENV, raising=False)
    monkeypatch.setattr(hw, "PLATE_MOVING", [0.0])
    monkeypatch.setattr(hw, "BUS_STUCK", [0.0])
    n = object.__new__(night.Night)
    blocks = {name: tmp_path / f"t-{name}" for name in ("N06", "N08")}
    n.spec = {"steps": [{"name": k, "kind": "collect", "session": str(v)} for k, v in blocks.items()]
              + [{"name": "ranges", "kind": "ranges"}, {"name": "accuracy", "kind": "accuracy"}]}
    n.state = {"done": {}}
    n.save = lambda **kv: n.state.update(kv)
    n.stream = None
    n.pose_stage, n.pose_held, n.unsolved_at_start, n._free = "open", True, None, (lambda q: True)
    n.logged = []
    n.log = n.logged.append
    return n, blocks


def take(block: Path, k: int, solved: bool = False, failed: bool = False):
    d = block / "configs" / f"p{k:02d}"
    d.mkdir(parents=True, exist_ok=True)
    (d / "meta.json").write_text("{}")
    if solved:
        (d / "est.json").write_text("{}")
    if failed:
        (d / "est.json.error").write_text("x")
    return d


def moves():
    return [c for c in FakeHand.calls if c[0] == "move"]


def test_the_targets_fold_the_fingers_in_order_and_the_thumb_only_in_the_fist():
    open_ = progress_pose.target("open", ROM)
    assert folded(open_) == set()
    assert folded(progress_pose.target("index", ROM)) == {"index_mcp", "index_pip"}
    assert folded(progress_pose.target("index_middle_ring", ROM)) == {f"{f}_{k}" for f in ("index", "middle", "ring")
                                                                      for k in ("mcp", "pip")}
    fist = progress_pose.target("fist", ROM)
    assert {"thumb_mcp", "thumb_dip", "pinky_mcp", "pinky_pip"} <= folded(fist)
    assert fist["index_mcp"] == 100.0 - progress_pose.MARGIN_DEG and fist["index_abd"] == 0.0 and fist["wrist"] == 0.0
    assert "thumb_mcp" not in folded(progress_pose.target("fist", ROM, thumb=False))
    # The planner refusing the full pose: a less folded one, or none.
    q = progress_pose.collision_free(fist, lambda q: q["index_mcp"] < 80)
    assert q["index_mcp"] == pytest.approx(0.8 * fist["index_mcp"])
    assert progress_pose.collision_free(fist, lambda q: False) is None


def test_nothing_moves_while_the_photos_are_being_taken(run):
    n, blocks = run
    take(blocks["N06"], 0)
    n.state["done"]["N06"] = {}
    n.progress_tick()                              # N08 still to take
    assert FakeHand.calls == []


def test_index_then_index_and_middle_at_half_of_the_poses_left_to_solve(run):
    n, blocks = run
    for k in range(10):
        take(blocks["N06"], k, solved=True)
    for k in range(10):
        take(blocks["N08"], k, solved=k < 2)      # 8 left to solve when the photos are done
    n.state["done"].update({"N06": {}, "N08": {}})
    n.progress_tick()
    assert [folded(m[1]) for m in moves()] == [{"index_mcp", "index_pip"}]
    assert FakeHand.calls[0] == ("torque", True) and FakeHand.calls[-1] == ("torque", False), "posed, then let go"
    assert moves()[0][2] == progress_pose.SPEED_DEG_S
    n.progress_tick()                              # nothing changed: the hand is not touched again
    assert len(moves()) == 1
    take(blocks["N08"], 2, solved=True)
    take(blocks["N08"], 3, failed=True)            # a failed solve counts as done
    take(blocks["N08"], 4, solved=True)            # 5 left: more than half of 8
    n.progress_tick()
    assert len(moves()) == 1
    take(blocks["N08"], 5, solved=True)            # 4 left: half
    n.progress_tick()
    assert folded(moves()[-1][1]) == {f"{f}_{k}" for f in ("index", "middle") for k in ("mcp", "pip")}


def test_the_measurement_ends_in_a_fist_or_keeps_index_and_middle_when_its_check_follows(run, out, monkeypatch):
    n, blocks = run
    paths.write_json(out / "hardstops.json", {"joint_ranges": {"path": "x/joint_ranges.yaml"}})   # it passed
    take(blocks["N06"], 0, solved=True)
    take(blocks["N08"], 0, solved=True)
    n.state["done"].update({"N06": {}, "N08": {}})
    n.progress_end()
    assert {"thumb_mcp", "pinky_pip"} <= folded(moves()[-1][1]), "a run on its own: a fist"
    n.pose_stage, n.pose_held = "open", True
    FakeHand.calls.clear()
    monkeypatch.setenv(progress_pose.THEN_ENV, "check")
    n.progress_end()
    assert folded(moves()[-1][1]) == {f"{f}_{k}" for f in ("index", "middle") for k in ("mcp", "pip")}


def test_the_check_shows_three_fingers_while_solved_posed_again_after_a_retake_and_a_fist_at_its_end(run, out):
    n, blocks = run
    n.spec = {"steps": [{"name": "C01", "kind": "collect", "session": str(blocks["N08"])},
                        {"name": "check", "kind": "check"}]}
    take(blocks["N08"], 0)
    n.state["done"]["C01"] = {}
    n.progress_tick()
    three = {f"{f}_{k}" for f in ("index", "middle", "ring") for k in ("mcp", "pip")}
    assert folded(moves()[-1][1]) == three
    n.progress_tick()
    assert len(moves()) == 1
    n.pose_held = False                            # night.retake: the collection moved the hand
    n.progress_tick()
    assert len(moves()) == 2 and folded(moves()[-1][1]) == three
    checked(n, ok=True)                            # its verdict: PASS
    n.progress_end()
    assert {"thumb_mcp", "pinky_pip"} <= folded(moves()[-1][1])


def test_never_back_never_while_the_plate_moves_or_a_motor_is_warm_and_not_in_a_research_night(run, monkeypatch):
    n, blocks = run
    n.pose_stage, n.pose_held = "index_middle", True
    n.show_progress("index")                       # an earlier stage: the hand keeps what it shows
    assert moves() == []
    n.pose_held = False
    hw.PLATE_MOVING[0] = 1e12
    n.show_progress("index_middle_ring")
    assert moves() == [] and n.pose_stage == "index_middle"
    hw.PLATE_MOVING[0] = 0.0
    FakeHand.hot = hw.PAUSE_TEMP_C + 1
    n.show_progress("index_middle_ring")
    assert moves() == [] and "a motor is at" in n.logged[-1]
    FakeHand.hot = 30.0
    n.show_progress("index_middle_ring")
    assert len(moves()) == 1
    monkeypatch.delenv(paths.CONSOLE_ENV)
    n.pose_held = False
    n.progress_end()
    assert len(moves()) == 1, "a night not started by the console never poses the hand for progress"


def test_a_failing_move_is_logged_and_the_torque_still_goes_off(run, monkeypatch):
    n, blocks = run

    def broken(self, goal, speed=None):
        raise RuntimeError("bus")
    monkeypatch.setattr(FakeHand, "move", broken)
    n.show_progress("index")
    assert "not shown" in n.logged[-1] and FakeHand.calls[-1] == ("torque", False)


def test_a_move_whose_way_collides_goes_through_the_open_hand_or_is_not_made():
    """The planner checks the whole straight move, not its end only."""
    # Index half-way down and the thumb curled together collide; each alone does not.
    free = lambda p: not (20 < p["index_mcp"] < 65 and p["thumb_mcp"] > 20)
    start, q = {"index_mcp": 70.0, "thumb_mcp": 0.0}, {"index_mcp": 10.0, "thumb_mcp": 60.0}
    assert free(start) and free(q) and not progress_pose.ramp_free(start, q, free)
    assert progress_pose.route(start, q, free) == [{"index_mcp": 0.0, "thumb_mcp": 0.0}, q]
    straight = {"index_mcp": 66.0, "thumb_mcp": 60.0}
    assert progress_pose.route(start, straight, free) == [straight]
    stuck = {"index_mcp": 70.0, "thumb_mcp": 30.0}           # its way to the open hand collides too
    assert free(stuck) and progress_pose.route(stuck, q, free) is None


def test_with_the_real_planner_every_move_between_stages_is_collision_free():
    """The review's case: straight from index + middle to the fist, the thumb meets the index tip."""
    from hand_study.configs import JOINTS
    from hand_study.plan import Builder
    free = Builder().c.free
    rom = {j: tuple(map(float, ROM_REAL[j])) for j in JOINTS}
    pose = lambda st: progress_pose.collision_free(progress_pose.target(st, rom), free)
    for a, b in zip(progress_pose.STAGES, progress_pose.STAGES[1:]):
        start, q = pose(a) or {j: 0.0 for j in rom}, pose(b)
        assert q is not None, b
        way = progress_pose.route(start, q, free)
        assert way is not None, f"{a} -> {b}"
        legs = zip([start, *way], way)
        assert all(progress_pose.ramp_free(x, y, free, 80) for x, y in legs), f"{a} -> {b}"


def test_show_progress_takes_the_way_route_gives(run):
    n, blocks = run
    # The curling thumb meets a folded index: straight from index + middle it collides, from open not.
    n._free = lambda p: not (20 < p.get("thumb_mcp", 0) < 80 and p.get("index_mcp", 0) > p.get("thumb_mcp", 0) + 30)
    FakeHand.seed = {"index_mcp": 92.0, "index_pip": 92.0, "middle_mcp": 92.0, "middle_pip": 92.0}
    n.pose_stage, n.pose_held = "index_middle", True
    n.show_progress("fist")
    assert [folded(m[1]) for m in moves()][0] == set(), "first to the open hand"
    assert "thumb_mcp" in folded(moves()[-1][1]) and "through the open hand" in n.logged[-1]
    assert FakeHand.calls[-1] == ("torque", False)


ROCK = {"middle_mcp", "middle_pip", "ring_mcp", "ring_pip", "thumb_cmc", "thumb_mcp", "thumb_dip"}


def checked(n, ok=True, differs=()):
    """The check's verdict, as Night.check writes it (proposed/check.json)."""
    from hand_study import hardstops
    hardstops.OUT.mkdir(parents=True, exist_ok=True)
    paths.write_json(hardstops.OUT / "check.json", {"ok": ok, "differs": list(differs)})


@pytest.fixture
def out(tmp_path, monkeypatch):
    from hand_study import hardstops
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    (tmp_path / "proposed").mkdir()
    return tmp_path / "proposed"


def ended(n):
    """The pose the run's end left (its last move), and the stage it is in."""
    return (folded(moves()[-1][1]) if moves() else None), n.pose_stage


@pytest.mark.parametrize("how", ["cut_short", "failed_step"])
def test_rock_on_for_a_night_cut_short_or_with_a_failed_step(run, out, how):
    n, blocks = run
    if how == "cut_short":
        n.state["cut_short"] = "N08"
    else:
        n.state["done"]["N06"] = {"failed": "RuntimeError()"}
    n.progress_end()
    assert ended(n) == (ROCK, "rock")


def test_a_pass_is_a_fist_or_index_and_middle_when_the_check_follows(run, out, monkeypatch):
    n, blocks = run
    paths.write_json(out / "hardstops.json", {"joint_ranges": {"path": "x/joint_ranges.yaml"}})
    n.progress_end()
    assert ended(n) == ({f"{f}_{k}" for f in ("index", "middle", "ring", "pinky") for k in ("mcp", "pip")}
                        | {"thumb_mcp", "thumb_dip"}, "fist")
    FakeHand.calls, n.pose_stage, n.pose_held = [], "open", True
    monkeypatch.setenv(progress_pose.THEN_ENV, "check")
    n.progress_end()
    assert ended(n) == ({"index_mcp", "index_pip", "middle_mcp", "middle_pip"}, "index_middle")


def test_a_measurement_that_recorded_no_range_ends_in_rock_on(run, out):
    n, blocks = run
    paths.write_json(out / "hardstops.json", {"joint_ranges": {"path": None, "recorded": []}})
    n.progress_end()
    assert ended(n) == (ROCK, "rock")


@pytest.mark.parametrize("ok, differs", [(False, ()), (True, ("index_mcp",))])
def test_a_check_whose_verdict_is_fail_never_ends_in_a_fist(run, out, ok, differs):
    """Its step ended (the ranges in force not the measured ones: the step passes, check_outcome
    fails) or it failed: before, the first ended in a fist."""
    n, blocks = run
    n.spec = {"steps": [{"name": "C01", "kind": "collect", "session": str(blocks["N08"])}, {"name": "check", "kind": "check"}]}
    checked(n, ok=ok, differs=differs)
    n.progress_end()
    assert ended(n) == (ROCK, "rock")


def test_an_aborted_run_ends_in_rock_on_where_safe(run, out):
    n, blocks = run
    n.fail_pose(night.MountStop({"rms_px": 9.5, "baseline_max_px": 6.0, "stopped_by": ["rms_gate"]}))
    assert ended(n) == (ROCK, "rock")
    for e in (hw.Safety("SAFETY: 80 °C"), KeyboardInterrupt()):     # a safety stop, the process ending
        FakeHand.calls, n.pose_stage, n.pose_held = [], "open", True
        n.fail_pose(e)
        assert FakeHand.calls == []


def test_nothing_moves_after_the_torque_latched_or_a_torque_off_in_the_run(run, out, monkeypatch):
    n, blocks = run
    monkeypatch.setattr(hw, "TORQUE_LATCH", [{"why": "E-STOP", "at": 0.0}])
    n.save = lambda **kv: n.state.update(kv)
    n.progress_end(failed=True)
    n.fail_pose(RuntimeError("x"))
    assert FakeHand.calls == []
    monkeypatch.setattr(hw, "TORQUE_LATCH", [None])
    n.state["torque_off"] = {"why": "the operator"}
    n.progress_end(failed=False)
    assert FakeHand.calls == []


def test_the_stage_chosen_for_each_ending():
    pick = progress_pose.final_stage
    assert pick(is_check=False, then=None, failed=False, latched=False) == "fist"            # passed
    assert pick(is_check=True, then=None, failed=False, latched=False) == "fist"             # with warnings too
    assert pick(is_check=False, then="check", failed=False, latched=False) == "index_middle"
    assert pick(is_check=False, then="check", failed=True, latched=False) == "rock"          # failed, mount stop
    assert pick(is_check=True, then=None, failed=True, latched=False) == "rock"              # check FAIL, stopped
    assert pick(is_check=False, then=None, failed=True, latched=True) is None                # torque off, E-STOP
    assert pick(is_check=False, then=None, failed=False, latched=True) is None
    assert pick(is_check=False, then=None, failed=True, latched=False, connected=False) is None


def test_the_thumb_tucks_at_rest_where_it_cannot_close_over_the_fingers(run):
    n, blocks = run
    n._free = lambda p: p.get("thumb_cmc", 0) == 0          # the thumb's base may not turn on this hand
    n.show_progress("rock")
    assert ended(n) == ({"middle_mcp", "middle_pip", "ring_mcp", "ring_pip"}, "rock")
    assert any("tucked at rest" in x for x in n.logged)


def test_a_stage_that_keeps_failing_is_left_after_its_tries_and_the_torque_goes_off_even_when_enabling_failed(run, monkeypatch):
    n, blocks = run

    def broken(self, on):
        FakeHand.calls.append(("torque", on))
        if on:
            raise RuntimeError("timeout")
    monkeypatch.setattr(FakeHand, "torque", broken)
    for _ in range(progress_pose.POSE_TRIES + 3):
        n.pose_held = n.pose_stage == "index" and n.pose_held
        n.show_progress("index")
    ons = [c for c in FakeHand.calls if c == ("torque", True)]
    assert len(ons) == progress_pose.POSE_TRIES, "no torque on every wait for an hour"
    assert FakeHand.calls[-1] == ("torque", False) and "given up" in n.logged[-1]


def test_never_with_a_motor_error_or_a_stuck_bus(run):
    n, blocks = run
    FakeHand.error = 32
    n.show_progress("index")
    assert FakeHand.calls == [] and "error" in n.logged[-1]
    FakeHand.error = 0
    hw.BUS_STUCK[0] = 1.0
    n.show_progress("index")
    assert FakeHand.calls == [] and "stuck" in n.logged[-1]


def test_the_wait_for_solves_shows_progress_and_collect_and_retake_let_go_of_the_pose(run, monkeypatch):
    """The hooks in night.py: each wait tick shows the stage; collecting moves the hand."""
    import inspect
    n, blocks = run
    ticks = []
    monkeypatch.setattr(night.Night, "progress_tick", lambda self: ticks.append(1))
    take(blocks["N08"], 0, solved=True)
    n.wait_for_solves([blocks["N08"]], "accuracy")
    assert ticks == [1]
    for name in ("collect", "retake"):
        assert "self.pose_held = False" in inspect.getsource(getattr(night.Night, name)), name
    src = inspect.getsource(night.Night.run)
    assert src.index('self.save(state="done")') < src.index("self.progress_end()")


def _model_rom(model: str) -> dict:
    import os

    import orca_core
    from orca_core.hand_config import OrcaHandConfig
    from hand_study.configs import JOINTS
    cfg = OrcaHandConfig.from_config_path(os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", model, "config.yaml"))
    return {j: tuple(map(float, cfg.joint_roms_dict[j])) for j in JOINTS}


@pytest.mark.parametrize("model", ["orcahand-left", "orcahand-right"])
def test_rock_on_targets_on_left_and_right_hands(model):
    """Index and pinky out, middle and ring curled to their flexed end less the margin, the thumb's base
    turned in (ROCK_THUMB) and its MCP and DIP curled (ROCK_THUMB_CURL); a left hand's joint angles are
    a right hand's (mirrored joints, the same ranges)."""
    rom = _model_rom(model)
    q = progress_pose.target("rock", rom)
    for f in ("index", "pinky"):
        assert q[f"{f}_mcp"] == q[f"{f}_pip"] == q[f"{f}_abd"] == 0.0
    for j in ("middle_mcp", "middle_pip", "ring_mcp", "ring_pip"):
        assert q[j] == pytest.approx(rom[j][1] - progress_pose.MARGIN_DEG)
    assert (q["thumb_cmc"], q["thumb_abd"]) == (6.0, max(-15.0, rom["thumb_abd"][0]))
    assert q["thumb_mcp"] == pytest.approx(0.6 * (rom["thumb_mcp"][1] - progress_pose.MARGIN_DEG))
    assert q["thumb_dip"] == pytest.approx(0.75 * (rom["thumb_dip"][1] - progress_pose.MARGIN_DEG))
    assert q["wrist"] == 0.0
    tucked = progress_pose.target("rock", rom, thumb=False)
    assert all(tucked[j] == 0.0 for j in ("thumb_cmc", "thumb_abd", "thumb_mcp", "thumb_dip"))
    assert progress_pose.target("rock", _model_rom("orcahand-left")) == progress_pose.target("rock", _model_rom("orcahand-right"))


@pytest.mark.parametrize("model", ["orcahand-left", "orcahand-right", None])
def test_with_the_real_planner_rock_on_is_reached_collision_free_from_every_stage(model):
    """The planner's free-space model (configs.Collider, the printed parts with their margins): rock on
    is accepted at a fold SCALES allows, its thumb lands over the curled middle and ring, and the way
    from every earlier stage is free at every point."""
    import numpy as np
    from hand_study.configs import JOINTS, REST
    from hand_study.plan import Builder
    c = Builder().c
    free = c.free
    rom = _model_rom(model) if model else {j: tuple(map(float, ROM_REAL[j])) for j in JOINTS}
    n = object.__new__(night.Night)
    n._free = free
    clear = lambda p: c.clearance({**REST, **p}, horizon=30.0)[0]        # every pair, however far
    q = progress_pose.collision_free(progress_pose.target("rock", rom), n.planner_clear(progress_pose.ROCK_CLEARANCE_MM))
    assert q is not None and q["thumb_mcp"] > 20 and q["middle_mcp"] > 45
    assert clear(q) >= 3.0                                      # Review 2 (M3): room for a hand that is off
    far = c.distances({**REST, **q}, horizon=30.0)
    assert ("middle_dp", "thumb_dp") in far and ("middle_dp", "thumb_dp") not in c.distances({**REST, **q})
    assert min(far[p] - c.margin[p] for p in far if "thumb_dp" in p) >= 3.0   # Review 3 (L2): the tips too
    for j in ("thumb_cmc", "thumb_abd", "thumb_mcp", "thumb_dip", "middle_mcp", "middle_pip", "ring_mcp", "ring_pip"):
        for e in (-5.0, 5.0):                                   # 5° off on any of them: no pair inside its margin
            assert free({**q, j: q[j] + e}), (j, e)
    poses = c.model.link_poses({**REST, **q})
    pts = {l: (poses[l].rotation @ cl.T).T + poses[l].translation * 1000 for l, cl in c.cloud.items()}
    near = lambda a, b: float(np.sqrt(((pts[a][::4, None] - pts[b][None, ::4]) ** 2).sum(-1)).min())
    for f in ("middle", "ring"):                          # over both curled fingers, well clear of them
        assert 8.0 < min(near("thumb_dp", f"{f}_ap"), near("thumb_dp", f"{f}_dp")) < 16.0
    for st in progress_pose.STAGES[:-1]:
        start = progress_pose.collision_free(progress_pose.target(st, rom), free) or {j: 0.0 for j in rom}
        way = progress_pose.route(start, q, free)
        assert way is not None, st
        assert all(progress_pose.ramp_free(x, y, free, 80) for x, y in zip([start, *way], way)), st


def test_the_rock_guard_looks_beyond_the_largest_margin_plus_its_room():
    """Review 3 (L2): the collider reports only pairs within its horizon; the guard's horizon covers
    3 mm beyond every pair's margin, so a thumb tip 2.6 mm beyond its 5 mm margin is seen and refused."""
    seen = []

    class C:
        margin = {("thumb_dp", "middle_dp"): 5.0, ("ring_ap", "middle_ap"): 1.5}

        def free(self, q):
            return True

        def clearance(self, q, horizon=None):
            seen.append(horizon)
            return (2.6, ("thumb_dp", "middle_dp")) if horizon and horizon > 8.6 else (float("inf"), ("", ""))
    n = object.__new__(night.Night)
    n._free = C().free
    assert n.planner_clear(3.0)({}) is False and seen == [9.0]


def test_run_hand_end_pose_runs_the_run_s_night_for_rock_on(tmp_path, monkeypatch):
    """The console's Stop killed the run: run_hand --end-pose poses the hand through the run's own night
    (its spec, its environment), which keeps every guard of show_progress."""
    import subprocess
    from types import SimpleNamespace
    from hand_study import run_hand
    from orca_core.utils.utils import write_yaml_atomic
    write_yaml_atomic(tmp_path / paths.RUN_FILE, {"tag": "t", "model": "orcahand-left", "hand": "h"})
    seen = {}
    monkeypatch.setattr(subprocess, "run", lambda cmd, **kw: (seen.update(cmd=cmd, **kw), SimpleNamespace(returncode=0))[1])
    assert run_hand.end_pose(tmp_path) == 0
    assert seen["cmd"][1:] == ["-m", "hand_study.night", "t", "--end-pose", "rock"]
    assert seen["env"][paths.RUN_ENV] == str(tmp_path) and seen["timeout"] == run_hand.END_POSE_TIMEOUT_S


@pytest.fixture
def real(tmp_path, monkeypatch):
    """A real Night(tag) of a console's measurement (its spec and state in night/), the hand, the plate,
    the stream and orca-ui stood in for."""
    FakeHand.calls, FakeHand.hot, FakeHand.seed, FakeHand.error = [], 30.0, {}, 0
    folder = tmp_path / "night"
    folder.mkdir()
    monkeypatch.setattr(night, "NIGHT", folder)
    monkeypatch.setattr(night, "Hand", FakeHand)
    monkeypatch.setattr(night, "ROM_OF", lambda j: ROM.get(j, (-20.0, 100.0)))
    monkeypatch.setattr(night, "collect_joints", lambda: list(ROM))
    monkeypatch.setattr(night.time, "sleep", lambda s: None)
    monkeypatch.setattr(night, "Stream", lambda: type("S", (), {"close": lambda self: None})())
    monkeypatch.setattr(night, "BUS_LOOK_S", 0.0)
    monkeypatch.setattr(hw, "BusWatch", lambda log=print: type("W", (), {"close": lambda self: None})())
    plate = {"busy": False}
    monkeypatch.setattr(night, "Turntable", lambda: type("T", (), {"state": lambda self: dict(plate)})())
    ui = {"hand": "ser-0013"}
    monkeypatch.setattr(night, "call", lambda path, body=None, timeout=0: {"hand": {"id": ui["hand"]}})
    monkeypatch.setattr(paths, "run_info", lambda study=None: {"hand": "ser-0013"})
    monkeypatch.setenv(paths.CONSOLE_ENV, "1")
    monkeypatch.delenv(progress_pose.THEN_ENV, raising=False)
    monkeypatch.setattr(hw, "PLATE_MOVING", [0.0])
    monkeypatch.setattr(hw, "BUS_STUCK", [0.0])
    monkeypatch.setattr(hw, "TORQUE_LATCH", [None])
    monkeypatch.setattr(hw, "HAND_SUSPECT", [None])
    monkeypatch.setattr(hw, "ON_SUSPECT", [None])
    monkeypatch.setattr(hw, "FAULTS", hw.FaultLog())
    monkeypatch.setattr(hw, "MOTORS", hw.MOTORS)
    monkeypatch.setattr(hw, "RESILIENT", hw.RESILIENT)
    monkeypatch.setattr(hw, "PAUSE", hw.PAUSE)      # Night(tag) under the console sets it: put back after the test
    (folder / "t.json").write_text(json.dumps({"tag": "t", "steps": [
        {"name": "N06", "kind": "collect", "session": str(tmp_path / "s")}, {"name": "ranges", "kind": "ranges"},
        {"name": "accuracy", "kind": "accuracy"}]}))

    def make(state=None):
        if state is not None:
            (folder / "t.state.json").write_text(json.dumps(state))
        n = night.Night("t", 1.0)
        n.stream, n._free = None, (lambda q: True)
        n.logged = []
        n.log = n.logged.append
        return n
    make.plate, make.ui, make.folder = plate, ui, folder
    return make


def _rocked():
    return bool(moves()) and folded(moves()[-1][1]) == ROCK


def _raised(make_exc):
    try:
        make_exc()
    except Exception as e:
        return e


def test_an_abort_after_a_lost_turn_or_a_motor_fault_never_poses(real):
    """Review 2 (H1): the console turns a lost turn into a plain Abort (rewrap), and a stuck joint
    that kept coming into an Abort from its MotorFault; the hand's frame is not trusted then."""
    n = real({"tag": "t", "started": 0.0, "done": {}, "errors": []})

    def lost_turn():
        try:
            raise hw.Wrapped("thumb_cmc lost its turn", [17])
        except hw.Wrapped:
            raise night.Abort("a motor lost its turn: recalibrate the hand, then Measure again")

    def kept_coming():
        raise night.Abort("N06: MotorFault('stuck') kept coming") from hw.MotorFault("stuck", [])

    for make_exc in (lost_turn, kept_coming, lambda: (_ for _ in ()).throw(hw.BusStuck("bus"))):
        FakeHand.calls = []
        e = _raised(make_exc)
        n.fail_pose(e)
        assert FakeHand.calls == [], (repr(e), n.logged)
    saved = json.loads((real.folder / "t.state.json").read_text())
    assert saved["hand_suspect"]["why"].startswith("Wrapped"), (saved, n.logged)


def test_a_motor_fault_recovered_earlier_in_the_run_keeps_any_end_pose_away(real):
    n = real({"tag": "t", "started": 0.0, "done": {}, "errors": []})
    hw.suspect_hand("a motor fault at N06: overload")             # recover() says so: on file at once
    assert json.loads((real.folder / "t.state.json").read_text())["hand_suspect"]["why"].startswith("a motor fault")
    n.fail_pose(night.Abort("the plate stopped short: no answer"))
    n.progress_end(failed=False)
    assert FakeHand.calls == []
    assert "motor problem" in n.logged[-1]
    # a resumed run of it: still suspect
    hw.HAND_SUSPECT[0] = None
    assert real().suspect()["why"].startswith("a motor fault")


@pytest.mark.parametrize("exc", [night.Abort("the check solved 5 of its 6 poses well"),
                                 night.Abort("the plate stopped short at 140°: no answer"),
                                 RuntimeError("a solve worker died")])
def test_a_harmless_failure_ends_in_rock_on(real, exc):
    n = real({"tag": "t", "started": 0.0, "done": {}, "errors": []})
    n.fail_pose(exc)
    assert _rocked() and n.pose_stage == "rock", n.logged


def test_the_end_pose_reads_the_run_s_own_state_file(real):
    """Review 2 (M2): Night.__init__ forgets a latch to resume; the end pose after a Stop reads the
    file: a torque off or a motor problem in the run, and nothing moves."""
    for state in ({"torque_off": {"why": "E-STOP"}}, {"hand_suspect": {"why": "a lost turn"}}):
        FakeHand.calls = []
        n = real({"tag": "t", "started": 0.0, "done": {}, "errors": [], **state})
        assert n.end_pose("rock") is False and FakeHand.calls == [] and "not shown" in n.logged[-1]


class MotorHand(FakeHand):
    """One Dynamixel (id 7, middle_mcp) for hw.recover: its position before and after the reboot."""
    pos = 1.0

    def motors(self):
        return {"motors": [{"id": 7, "joint": "middle_mcp", "hw_error": 0, "position": MotorHand.pos,
                            "temp_c": 30, "current_ma": 0}]}


def _fault():
    return hw.MotorFault("hardware error [('middle_mcp', 32, ['overload'])]",
                         [{"id": 7, "joint": "middle_mcp", "hw_error": 32, "position": 1.0}])


def _end_pose_after_a_stop(real, state: dict, faults: str) -> tuple[bool, list]:
    """The --end-pose process after the console's Stop (a SIGKILL: no except, no finally): fresh
    globals, the run's files as the kill left them."""
    (real.folder / "t.state.json").write_text(json.dumps(state))
    (real.folder / "t-faults.jsonl").write_text(faults)
    hw.HAND_SUSPECT[0], hw.TORQUE_LATCH[0] = None, None
    FakeHand.calls = []
    e = real()
    return e.end_pose("rock"), FakeHand.calls


@pytest.mark.parametrize("lose_turn", [True, False])
def test_a_stop_right_after_a_motor_fault_reboot_never_poses(real, monkeypatch, lose_turn):
    """Review 3 (H1b): a step's MotorFault, recovered by the run's own handler (a reboot that loses
    the turn, or not). The Stop lands at the reboot, before the run saves anything: the state file
    already says the hand is suspect, and the faults file says it too; either one keeps the end
    pose away."""
    MotorHand.pos = 1.0
    at_reboot = {}

    def ui(path, body=None, timeout=0):
        if path.endswith("/reboot"):
            at_reboot["state"] = json.loads((real.folder / "t.state.json").read_text())
            at_reboot["faults"] = (real.folder / "t-faults.jsonl").read_text()
            if lose_turn:
                MotorHand.pos = 1.0 + 6.2832
        return {}
    monkeypatch.setattr(hw, "call", ui)
    monkeypatch.setattr(night, "Hand", MotorHand)
    monkeypatch.setattr(night.Night, "step_faulty", lambda self, st: (_ for _ in ()).throw(_fault()), raising=False)
    (real.folder / "t.json").write_text(json.dumps({"tag": "t", "steps": [{"name": "N06", "kind": "step_faulty"},
                                                                          {"name": "accuracy", "kind": "accuracy"}]}))
    n = real()
    n.save = (lambda save: lambda **kv: (save(**kv) if "hand_suspect" in kv else None))(n.save)   # only the hook's
    try:
        n.run()
    except BaseException:
        pass
    assert at_reboot["state"]["hand_suspect"]["why"].startswith("a motor fault"), at_reboot
    assert at_reboot["faults"].strip()
    monkeypatch.setattr(night, "Hand", FakeHand)
    clean = {k: v for k, v in at_reboot["state"].items() if k != "hand_suspect"}
    for state, faults in ((at_reboot["state"], ""), (clean, at_reboot["faults"]), (at_reboot["state"], at_reboot["faults"])):
        posed, calls = _end_pose_after_a_stop(real, state, faults)
        assert posed is False and calls == [], (state, faults)


def test_a_fault_recovered_inside_a_collection_step_keeps_the_end_pose_away(real, monkeypatch):
    """Review 3 (H1b): collect.py recovers a MotorFault itself and goes on for minutes; a Stop then
    (no save of the run's since) gets no end pose."""
    MotorHand.pos = 1.0
    monkeypatch.setattr(hw, "call", lambda path, body=None, timeout=0: {})
    seen = {}

    def collect(self, st):
        try:
            raise _fault()
        except hw.MotorFault as e:
            hw.recover(MotorHand(), e, "N06/p03#0", self.log)        # collect.py: back, the step goes on
        seen["state"] = json.loads((real.folder / "t.state.json").read_text())
        raise KeyboardInterrupt                                     # the Stop (a kill: nothing saved)
    monkeypatch.setattr(night.Night, "step_faulty", collect, raising=False)
    (real.folder / "t.json").write_text(json.dumps({"tag": "t", "steps": [{"name": "N06", "kind": "step_faulty"}]}))
    n = real()
    with pytest.raises(KeyboardInterrupt):
        n.run()
    assert seen["state"]["hand_suspect"]["why"].startswith("a motor fault at N06/p03#0")
    faults = (real.folder / "t-faults.jsonl").read_text()
    assert any("back" in x for x in n.logged), n.logged
    clean = {k: v for k, v in seen["state"].items() if k != "hand_suspect"}
    for state, faults in ((seen["state"], ""), (clean, faults)):
        posed, calls = _end_pose_after_a_stop(real, state, faults)
        assert posed is False and calls == [], (state, faults)


def test_rock_on_is_never_shown_twice(real, out, monkeypatch):
    """Review 3 (L3): a run whose night already ended in rock on (a failed check, no range recorded)
    is not posed again, by run_hand after its finish or by the console after a Stop."""
    from hand_study import run_hand
    n = real({"tag": "t", "started": 0.0, "done": {}, "errors": []})
    n.progress_end(failed=True)
    assert _rocked()
    state = json.loads((real.folder / "t.state.json").read_text())
    assert state["end_stage"] == "rock"
    assert not run_hand.after_finish_pose({**state, "state": "done"}, complete=False)
    FakeHand.calls = []
    assert real().end_pose("rock") is False and FakeHand.calls == []
    # the night ended in its pass pose, the run then failed its finish: rock on once
    assert run_hand.after_finish_pose({"state": "done", "end_stage": "fist"}, complete=False)
    assert not run_hand.after_finish_pose({"state": "done", "end_stage": "fist"}, complete=True)
    assert not run_hand.after_finish_pose({"state": "failed"}, complete=False)
    monkeypatch.delenv(paths.CONSOLE_ENV)
    assert not run_hand.after_finish_pose({"state": "done", "end_stage": "fist"}, complete=False)
    # a resumed run may end again
    assert "end_stage" not in real().state


def test_the_end_pose_keeps_the_run_s_guards(real):
    """Another hand connected, the plate turning, the bus erring: nothing moves."""
    state = {"tag": "t", "started": 0.0, "done": {}, "errors": []}
    real.ui["hand"] = "ser-0012"
    assert real(state).end_pose("rock") is False and FakeHand.calls == []
    real.ui["hand"] = "ser-0013"
    real.plate["busy"] = True
    assert real(state).end_pose("rock") is False and FakeHand.calls == []
    real.plate["busy"] = False
    hw.BUS_STUCK[0] = 1.0
    n = real(state)
    hw.BUS_STUCK[0] = 1.0                                        # what the watcher found meanwhile
    assert n.end_pose("rock") is False and FakeHand.calls == [] and "bus" in n.logged[-1]
    hw.BUS_STUCK[0] = 0.0
    n = real(state)
    assert n.end_pose("rock") is True and _rocked()
    assert json.loads((real.folder / "t.state.json").read_text()) == state, "the run's record stays the run's"


def test_a_measurement_without_its_fit_is_a_failure_as_run_hand_says(real, tmp_path, monkeypatch):
    from hand_study import hardstops
    monkeypatch.setattr(hardstops, "OUT", tmp_path / "proposed")
    n = real({"tag": "t", "started": 0.0, "done": {}, "errors": []})
    assert n.run_failed()                                          # no hardstops.json: never a fist

