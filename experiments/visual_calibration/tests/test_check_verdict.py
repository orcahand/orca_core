"""The camera check's verdict (scoring.check_verdict, scoring.rejudge): the joints against their capped
margins, the commanded error, the poses solved; and what each fail asks for."""
import pytest

from hand_study import run_hand, scoring
from hand_study.configs import JOINTS


def joints(**over):
    """A check's joints: every joint at the measurement's own RMS on the same poses, but `over`
    ({joint: rms}); judged by today's margins."""
    out = {}
    for j in JOINTS:
        rms = over.get(j, 1.5)
        out[j] = {"n": 12, "n_check": 12, "rms": rms, "reference": 1.5, "margin": 9.9, "limit": 1.5 + 9.9, "state": "pass"}
    return out


def check(steer=2.4, n=12, short=1.7, poses=12, **over):
    return {"n": n, "poses": 12, "min_solved": 10, "joints": joints(**over), "failed": [], "differs": [],
            "steering": {"steer": {"rms": steer, "poses": poses}, "read": {"rms": 1.8, "poses": poses},
                         "short": {"rms": short, "poses": poses}}}


def test_the_margins_are_capped_so_a_map_off_by_6_deg_on_thumb_dip_fails_its_check():
    """P7 of hand-D (4 Dec): thumb_dip 4.96° on its check against the measurement's 2.10° on the same
    poses passed its old 2.95° margin; capped at 2.0° it fails, and that is a map to measure again."""
    assert max(scoring.CHECK_MARGIN_DEG.values()) == scoring.CHECK_MARGIN_CAP_DEG == 2.0
    assert scoring.CHECK_MARGIN_DEG["wrist"] == 0.5 and scoring.CHECK_MARGIN_DEG["index_abd"] == 1.05
    res = check(steer=2.56)
    res["joints"]["thumb_dip"].update(rms=4.96, reference=2.1, margin=2.95, limit=5.05, state="pass")
    old = dict(res, ok=True)
    got = scoring.rejudge(old)
    assert got["joints"]["thumb_dip"]["limit"] == 4.1 and got["joints"]["thumb_dip"]["state"] == "fail"
    assert got["failed"] == ["thumb_dip"] and got["ok"] is False
    v = got["verdict"]
    assert v["state"] == "fail" and v["action"] == "remeasure" and "thumb_dip 4.96° over its limit 4.1°" in v["fail"][0]
    assert v["map_fail"] and not v["motor_high"]
    assert scoring.rejudge(check())["verdict"] == {**v, "state": "pass", "fail": [], "action": None, "steer": 2.4,
                                                    "look_at": [], "map_fail": False}


@pytest.mark.parametrize("steer, state", [(2.4, "pass"), (4.24, "pass"), (4.25, "warn"), (4.94, "warn"), (4.95, "fail")])
def test_the_commanded_error_passes_up_to_4_2_warns_up_to_4_9_and_fails_over_as_the_page_shows_it(steer, state):
    v = scoring.check_verdict(check(steer=steer))
    assert v["state"] == state and v["steer"] == steer
    if state == "warn":
        assert v["look_at"][0].startswith(f"commanded error {steer:.2f}° is over 4.2° (reading error 1.80°, motor error 1.70°)")
    if state == "fail":   # Diego, 4 Dec: not the map's failure; the hand does not ship, it is set aside
        assert v["action"] == scoring.SET_ASIDE and v["steer_high"] and not v["map_fail"]
        assert v["fail"][0].startswith("commanded error 4.95° is over 4.9°")


@pytest.mark.parametrize("steer", [2.4, 4.5, 5.2])
def test_a_high_motor_error_fails_whatever_the_commanded_error_and_sets_the_hand_aside(steer):
    """Diego, 4 Dec: a motor error over 3.5 deg (as shown) is flagged at any commanded error; a re-measure
    cannot fix it, so the action is to set the hand aside and tell Diego, never a re-measure."""
    v = scoring.check_verdict(check(steer=steer, short=3.56))
    assert v["state"] == "fail" and v["action"] == scoring.SET_ASIDE and v["motor_high"] and v["motor"] == 3.56
    assert v["fail"][-1].startswith("motor error 3.56° is over 3.5°") and "measuring again does not fix that" in v["fail"][-1]
    assert not v["map_fail"] and v["steer_high"] is (steer > 4.9)     # a commanded error over 4.9 is said too
    if steer > 4.9:
        assert v["fail"][0].startswith("commanded error 5.20° is over 4.9°") and len(v["fail"]) == 2
    assert not scoring.check_verdict(check(short=3.54))["motor_high"]       # shows 3.5: not over
    assert not scoring.check_verdict(check(short=9.0, poses=5))["motor_high"]   # too few poses: not judged


def test_too_few_poses_with_a_high_motor_error_is_a_check_again_first():
    """The photos are what to fix first: the motor error over its level is said, not yet judged, so the
    hand is not set aside on it (the check taken again tells)."""
    res = check(n=8, short=3.8)
    res["verdict"] = v = scoring.check_verdict(res)
    assert v["action"] == "check_again" and not v["motor_high"] and not v["map_fail"]
    assert v["fail"][0].startswith("motor error 3.80° is over 3.5°: on too few poses solved well to decide")
    assert "set the hand aside" not in run_hand.check_failed(res)


def test_a_joint_over_its_limit_and_a_high_motor_error_say_both_and_set_the_hand_aside_first():
    res = check(short=3.8)
    res["joints"]["thumb_dip"].update(rms=6.0, reference=2.0, state="fail")
    res["failed"] = ["thumb_dip"]
    v = scoring.rejudge(res)["verdict"]
    assert v["action"] == scoring.SET_ASIDE and v["map_fail"] and v["motor_high"] and len(v["fail"]) == 2
    assert "thumb_dip 6.0° over its limit" in v["fail"][0] and v["fail"][1].startswith("motor error 3.80°")
    res["verdict"] = v
    assert "the motor error 3.80° is over 3.5° (set the hand aside" in run_hand.check_failed(res)


def test_a_commanded_error_on_too_few_poses_or_not_scored_is_not_judged():
    assert scoring.check_verdict(check(steer=9.0, poses=5))["state"] == "pass"
    res = check()
    res["steering"] = {"error": "KeyError('x')"}
    v = scoring.check_verdict(res)
    assert v["state"] == "pass" and v["steer"] is None and v["steer_scored"] is False


def test_too_few_poses_solved_is_a_check_again_never_a_remeasure():
    res = check(n=8, steer=5.5)
    res["failed"] = ["middle_pip"]
    v = scoring.check_verdict(res)
    assert v["state"] == "fail" and v["action"] == "check_again" and len(v["fail"]) == 3 and not v["map_fail"]
    assert not v["steer_high"] and v["fail"][1].endswith("on too few poses solved well to decide; the check again tells")


def test_a_joint_within_its_limit_only_on_new_photos_is_something_to_look_at():
    res = check()
    res["joints"]["index_pip"]["first"] = {"rms": 9.0, "state": "fail"}
    v = scoring.check_verdict(res)
    assert v["state"] == "warn" and v["look_at"] == ["index_pip: over its limit on the first photos, within it on new ones"]


def test_a_check_s_verdict_comes_with_its_numbers_and_a_failed_steer_is_its_failure(monkeypatch):
    res = check(steer=5.2)
    res["verdict"] = scoring.check_verdict(res)
    assert "the commanded error 5.20° is over 4.9° (set the hand aside and tell Diego)" in run_hand.check_failed(res)
