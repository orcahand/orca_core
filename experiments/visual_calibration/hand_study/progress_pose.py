"""The hand shows a run's progress while it would otherwise sit idle (Diego, 1 Dec 2026).

Only while the run waits on the computer, after its photos (never while it poses the hand or turns
the plate), the hand is posed, then let go with its torque off: it holds a pose well that way.

- before the measurement's photos are done: as it is (all fingers up);
- the measurement's photos done, the last of them being solved: index down;
- half of the poses left to solve at that moment solved: index and middle down, kept until the
  camera check poses the hand (through the board write, torque off);
- the camera check's photos done, being solved: index, middle and ring down;
- the run done and passed: a fist (passed with warnings too: the screen says to tell Diego), unless
  the console said another run follows (THEN_ENV: the one button's measurement, before its camera
  check), where the hand keeps index and middle down;
- the run failed (a step failed, it was cut short by its deadline, it stopped at the mount gate, or
  its camera check's verdict is FAIL) or the operator stopped the one button (Stop, posed by the
  console after the run ended: run_hand --end-pose): "rock on" (Diego, 2 Dec), index and pinky out,
  middle and ring curled, the thumb closed over them; where the thumb cannot reach over them safely,
  it stays tucked at rest (said in the log).

Never after the operator's torque off or an E-STOP (the torque latch wins: nothing turns the torque
on again), and never on a hand that is not connected (final_stage, Night.show_progress).

A stage is never undone within a run; the hand is posed again when the run moved it since (a retake).
Every move is checked by the motion planner along its way, not only at its end (route): the fist's
curling thumb meets the index straight from a fold, so it goes through the open hand; a thumb closing
over curled fingers goes last, once they are curled.
"""

from __future__ import annotations

STAGES = ("open", "index", "index_middle", "index_middle_ring", "fist", "rock")
FOLDS = {"open": (), "index": ("index",), "index_middle": ("index", "middle"),
         "index_middle_ring": ("index", "middle", "ring"), "fist": ("index", "middle", "ring", "pinky"),
         "rock": ("middle", "ring")}
FAIL_STAGE = "rock"           # a run that failed, or the one button stopped by the operator
# "Rock on": the thumb closed over the curled middle and ring. Picked with the planner's collision model
# (configs.Collider, 2 Dec) for room rather than a tight fit:
# it goes to hands whose check failed, the likeliest to be off. The pose is taken only with
# ROCK_CLEARANCE_MM beyond every pair's margin (Night.planner_clear), here at 0.6 of the full fold:
# every pair 3.3 mm beyond its margin (the closest: the curled middle and ring tips), the thumb 11-12 mm
# from the curled fingers (its tip's margin is 5 mm), and each of the thumb's and the curled fingers'
# joints may be 5° off either way (6° on the study's ranges) with no pair inside its margin.
ROCK_THUMB = {"thumb_cmc": 6.0, "thumb_abd": -15.0}
ROCK_THUMB_CURL = {"thumb_mcp": 0.6, "thumb_dip": 0.75}
ROCK_CLEARANCE_MM = 3.0       # the rock pose's room beyond the planner's margins
THEN_ENV = "STUDY_RUN_THEN"   # set by orca-ui when another run of the same hand follows this one
MARGIN_DEG = 8.0              # a folded joint stops this far short of its range's flexed end
SPEED_DEG_S = 30.0
SCALES = (1.0, 0.8, 0.6)      # a pose the planner finds colliding is tried less folded
POSE_TRIES = 3                # a stage that failed this often is left (retried every wait otherwise)


def rank(stage: str) -> int:
    return STAGES.index(stage)


def target(stage: str, rom: dict[str, tuple[float, float]], thumb: bool = True) -> dict[str, float]:
    """The joint angles of `stage` (deg): every joint at 0 but the folded fingers' MCP and PIP, at
    their range's flexed end less MARGIN_DEG; a fist also curls the thumb's MCP and DIP, "rock on"
    closes the thumb over the curled middle and ring (ROCK_THUMB, ROCK_THUMB_CURL); `thumb` False:
    the thumb tucked at rest (all its joints at 0)."""
    q = {j: 0.0 for j in rom}
    folded = [f"{f}_{k}" for f in FOLDS[stage] for k in ("mcp", "pip")]
    if stage == "fist" and thumb:
        folded += ["thumb_mcp", "thumb_dip"]
    for j in folded:
        if j in rom:
            q[j] = max(float(rom[j][1]) - MARGIN_DEG, 0.0)
    if stage == "rock" and thumb:
        for j, v in ROCK_THUMB.items():
            if j in rom:
                q[j] = min(max(v, float(rom[j][0])), float(rom[j][1]))
        for j, share in ROCK_THUMB_CURL.items():
            if j in rom:
                q[j] = share * max(float(rom[j][1]) - MARGIN_DEG, 0.0)
    return q


def collision_free(q: dict[str, float], free) -> dict[str, float] | None:
    """`q`, or `q` less folded (SCALES), the first the planner's `free(q)` accepts; None if none is."""
    for f in SCALES:
        qq = {j: v * f for j, v in q.items()}
        if free(qq):
            return qq
    return None


RAMP_SAMPLES = 40             # points along a straight move the planner checks


def ramp_free(start: dict[str, float], goal: dict[str, float], free, n: int = RAMP_SAMPLES) -> bool:
    """Whether the straight move from `start` to `goal` (as hw.Hand.move ramps it: every joint of
    `goal`, from `start`'s value, 0 when it has none) stays collision-free at `n` points on the way."""
    a = {j: float(start.get(j, 0.0)) for j in goal}
    return all(free({j: a[j] + k / n * (goal[j] - a[j]) for j in goal}) for k in range(1, n + 1))


def route(start: dict[str, float], q: dict[str, float], free) -> list[dict[str, float]] | None:
    """The waypoints from `start` to `q` with every move collision-free: straight, else through the
    open hand (all at 0: a fold from another fold can sweep a finger through the curling thumb), else
    the fingers first with the thumb at rest and the thumb last (a thumb closing over curled fingers
    must not sweep through them while they curl), from where the hand is or from the open hand; None
    when none is (the pose is not shown)."""
    open_ = {j: 0.0 for j in q}
    tucked = {**q, **{j: 0.0 for j in q if j.startswith("thumb")}}
    ways = [[q], [open_, q]] + ([[tucked, q], [open_, tucked, q]] if tucked != q else [])
    for way in ways:
        legs = [start, *way]
        if all(free(p) for p in way[:-1]) and all(ramp_free(a, b, free) for a, b in zip(legs, legs[1:])):
            return way
    return None


def measure_stage(unsolved: int, unsolved_at_start: int) -> str:
    """The measurement's stage while its last photos are solved: index, then index and middle once
    half of the poses left to solve when the photos were done are solved."""
    return "index_middle" if unsolved <= unsolved_at_start / 2 else "index"


def end_stage(is_check: bool, then: str | None) -> str:
    """The stage a run that finished every step and passed leaves the hand in."""
    return "index_middle" if then and not is_check else "fist"


def final_stage(*, is_check: bool, then: str | None, failed: bool, latched: bool,
                connected: bool = True) -> str | None:
    """The pose a run ends with: None after the operator's torque off or an E-STOP (`latched`: the
    torque latch wins, nothing turns the torque on again) or with the hand not connected; "rock on"
    when it failed (a failed step, cut short, a mount stop, a camera check whose verdict is FAIL) or
    the operator stopped it; else end_stage (a pass, with warnings too: a fist)."""
    if latched or not connected:
        return None
    return FAIL_STAGE if failed else end_stage(is_check, then)
