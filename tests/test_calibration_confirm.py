"""A motor calibration confirmed by a second attempt, from an opened hand.

On the rig (2 Dec 2026) a calibration started from a photo run's last pose
(fingers flexed, torque off) drove thumb_cmc into the fingers: the stall was
read as its hardstop, 6 of 7 times, and the routine still answered "done,
calibrated". These simulate that hand: a mock whose thumb is stopped short
by an obstacle, either scripted per attempt or by the flexed fingers.
"""

import os

import numpy as np
import pytest

from orca_core import MockOrcaHand
from orca_core.constants import EXTEND, FLEX
from orca_core.maintenance import calibration_routine
from orca_core.maintenance.calibration_routine import CalibrationNotConfirmed
from orca_core.utils.utils import read_yaml
from tests._helpers import copy_model_config, hand_calibration_file

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL_DIR = os.path.join(REPO_ROOT, "orca_core", "models", "v2", "orcahand-right")
THUMB = "thumb_cmc"


@pytest.fixture
def hand(tmp_path):
    copy_model_config(os.path.join(MODEL_DIR, "config.yaml"), tmp_path / "config.yaml")
    h = MockOrcaHand(config_path=str(tmp_path / "config.yaml"))
    ok, msg = h.connect()
    assert ok, msg
    try:
        yield h
    finally:
        h.disconnect()


class Thumb:
    """thumb_cmc's flex travel stopped at ``at`` rad (in its flex direction)
    during the attempts named in ``blocked`` ({attempt: at}), or, with
    ``by_fingers``, while index_mcp is in the flexed half of its travel."""

    def __init__(self, hand, blocked=None, by_fingers=False):
        self.hand, self.blocked, self.by_fingers = hand, dict(blocked or {}), by_fingers
        self.client = hand.motor_client
        self.motor = hand.config.joint_to_motor_map[THUMB]
        self.sign = calibration_routine._direction_sign(hand, THUMB, FLEX)
        self.index = hand.config.joint_to_motor_map["index_mcp"]
        self.index_sign = calibration_routine._direction_sign(hand, "index_mcp", FLEX)
        self.attempt = 0
        self.events = []
        real = self.client.write_desired_pos

        def write(motor_ids, positions):
            real(motor_ids, positions)
            at = self.stop_now()
            if at is not None and self.motor in list(motor_ids):
                pos = self.client._pos[self.motor]
                self.client._pos[self.motor] = min(pos, at) if self.sign > 0 else max(pos, -at)

        self.client.write_desired_pos = write

    def stop_now(self):
        if self.by_fingers and self.index_sign * self.client._pos[self.index] > 0.3:
            return 0.2
        return self.blocked.get(self.attempt)

    def __call__(self, event):
        self.events.append(event)
        if event["event"] == "calibration_attempt_started":
            self.attempt = event["attempt"]

    def names(self, name):
        return [e for e in self.events if e["event"] == name]


def _upper_deg(hand):
    """thumb_cmc's stop in its flex direction (motor degrees)."""
    sign = calibration_routine._direction_sign(hand, THUMB, FLEX)
    limits = hand.calibration.motor_limits_dict[hand.config.joint_to_motor_map[THUMB]]
    return np.degrees(limits[1] if sign > 0 else limits[0])


def _run(hand, thumb, **kw):
    return calibration_routine.run_calibration(
        hand, joints=[THUMB, "index_mcp"], progress_callback=thumb, persist=False, **kw)


def test_two_agreeing_attempts_are_accepted_with_no_third(hand):
    # Attempt 2 stops 1.1 motor degrees short of attempt 1: within the tolerance.
    thumb = Thumb(hand, blocked={2: 1.0 - np.radians(1.1)})
    result = _run(hand, thumb, confirm=True)

    assert result is not None and result is hand.calibration
    started = thumb.names("calibration_attempt_started")
    assert [e["attempt"] for e in started] == [1, 2]
    assert [e["opens_hand"] for e in started] == [True, True]    # every attempt from the opened hand
    assert len(thumb.names("fingers_opening")) == 2
    assert thumb.names("calibration_confirmed")[0]["pair"] == [1, 2]
    assert len(thumb.names("calibration_done")) == 1             # said once, for the accepted one
    assert _upper_deg(hand) == pytest.approx(np.degrees(1.0) - 1.1, abs=0.2)


def test_a_short_first_attempt_is_settled_by_attempts_two_and_three(hand):
    thumb = Thumb(hand, blocked={1: 0.3})          # 40 motor degrees short
    _run(hand, thumb, confirm=True)

    started = thumb.names("calibration_attempt_started")
    assert [e["attempt"] for e in started] == [1, 2, 3]
    assert [e["opens_hand"] for e in started] == [True, True, True]
    assert len(thumb.names("fingers_opening")) == 3
    disagree = thumb.names("calibration_attempts_disagree")[0]
    assert {(m["joint"], m["stop"]) for m in disagree["motors"]} >= {(THUMB, "upper" if thumb.sign > 0 else "lower")}
    assert thumb.names("calibration_confirmed")[0]["pair"] == [2, 3]
    assert _upper_deg(hand) == pytest.approx(np.degrees(1.0), abs=0.2)   # the full travel, not the stall
    assert not thumb.names("calibration_failed")


def test_a_disagreement_is_settled_by_a_third_that_agrees_with_the_first(hand):
    thumb = Thumb(hand, blocked={2: 0.5})
    _run(hand, thumb, confirm=True)

    assert thumb.names("calibration_confirmed")[0]["pair"] == [1, 3]
    assert _upper_deg(hand) == pytest.approx(np.degrees(1.0), abs=0.2)


def test_three_disagreeing_attempts_fail_loudly_and_keep_the_calibration_in_force(hand, tmp_path):
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)     # the calibration in force
    path = hand_calibration_file(tmp_path)
    on_file = path.read_text()
    before = {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()}

    thumb = Thumb(hand, blocked={1: 0.3, 2: 0.6, 3: -0.1})
    with pytest.raises(CalibrationNotConfirmed) as raised:
        hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True,
                       progress_callback=thumb)

    report = raised.value.report
    assert report["calibrated"] is False and report["attempts"] == 3
    worst = report["disagreeing_motors"][0]
    assert worst["joint"] == THUMB and worst["motor"] == thumb.motor
    assert len(worst["values_deg"]) == 3 and worst["spread_deg"] > 20
    assert len(report["travel_deg"][THUMB]) == 3
    message = str(raised.value)
    assert message.startswith("Motor calibration failed") and THUMB in message
    assert "calibrate again" in message
    assert thumb.names("calibration_failed")[0]["message"] == message
    # Nothing of the attempts is in force or on file; the hand is let go.
    assert {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()} == before
    assert path.read_text() == on_file
    assert not any(hand.motor_client._torque_enabled.values())


@pytest.mark.parametrize("stop_in, blocked", [
    (2, {1: 0.3}),                  # a short attempt 1, then a Stop: the short stop must not be kept
    (3, {1: 0.3}),                  # a Stop after the disagreement, in attempt 3
])
def test_a_stop_writes_nothing_and_keeps_the_calibration_in_force(hand, tmp_path, stop_in, blocked):
    """The operator's Stop, an E-STOP or a caller's time limit during a confirmed calibration."""
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    path = hand_calibration_file(tmp_path)
    on_file = path.read_text()
    sequence = hand.calibration_info["sequence"]
    before = {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()}
    thumb = Thumb(hand, blocked=blocked)

    def stop(event):
        thumb(event)
        if event["event"] == "step_done" and thumb.attempt == stop_in:
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    assert path.read_text() == on_file and hand.calibration_info["sequence"] == sequence
    assert {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()} == before
    assert not thumb.names("calibration_confirmed") and not thumb.names("calibration_file")
    said = thumb.names("calibration_not_saved")[0]
    assert said["previous_kept"] is True and "calibration in force before is kept" in said["message"]
    assert not any(hand.motor_client._torque_enabled.values())


def test_a_stop_in_attempt_three_s_opening_writes_nothing(hand, tmp_path):
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    on_file = hand_calibration_file(tmp_path).read_text()
    thumb = Thumb(hand, blocked={1: 0.3})

    def stop(event):
        thumb(event)
        if event["event"] == "fingers_opening" and thumb.attempt == 3:
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    assert hand_calibration_file(tmp_path).read_text() == on_file
    assert thumb.names("calibration_not_saved")


@pytest.fixture
def feetech_hand(tmp_path):
    """The same hand on Feetech motors: every attempt re-zeroes each motor's offset."""
    from orca_core.utils import update_yaml
    from orca_core.utils.cli import create_hand

    copy_model_config(os.path.join(MODEL_DIR, "config.yaml"), tmp_path / "config.yaml")
    update_yaml(str(tmp_path / "config.yaml"), "motor_type", "feetech")
    h = create_hand(str(tmp_path / "config.yaml"), use_mock=True)
    ok, msg = h.connect()
    assert ok, msg
    assert h.motor_client.requires_offset_calibration
    try:
        yield h
    finally:
        h.disconnect()


def _reloaded(tmp_path):
    """Whether the file reads as calibrated at the next connect (what the console's session loads
    after the calibration's maintenance hand let go). A mock hand fills and flags its own limits in
    memory, so the file is read as a hand reads it."""
    from orca_core.calibration import result_from_mapping

    doc = read_yaml(str(hand_calibration_file(tmp_path)))
    return result_from_mapping(doc, sorted(doc["motor_limits"])).calibrated


def _file_doc(tmp_path):
    return read_yaml(str(hand_calibration_file(tmp_path)))


def test_a_stop_on_a_feetech_hand_marks_its_file_not_calibrated(feetech_hand, tmp_path):
    """Attempt 1 re-zeroed the offsets: the old limits are in another frame. A Stop puts them back in
    memory marked not calibrated, and the file says so too, so the next connect does not load them as
    calibrated. Only that flag changes: no new calibration is started."""
    hand = feetech_hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    assert _file_doc(tmp_path)["calibrated"] is True and _reloaded(tmp_path) is True
    doc = _file_doc(tmp_path)
    sequence = hand.calibration_info["sequence"]
    thumb = Thumb(hand)

    def stop(event):
        thumb(event)
        if event["event"] == "step_done" and thumb.attempt == 2:
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    said = thumb.names("calibration_not_saved")[0]
    assert said["previous_kept"] is False and "marked not calibrated, in its calibration file too" in said["message"]
    assert hand.calibrated is False
    after = _file_doc(tmp_path)
    assert after["calibrated"] is False
    assert {k: v for k, v in after.items() if k != "calibrated"} == {k: v for k, v in doc.items() if k != "calibrated"}
    assert hand.calibration_info["sequence"] == sequence and not thumb.names("calibration_file")
    assert _reloaded(tmp_path) is False


def test_a_failed_confirmation_on_a_feetech_hand_marks_its_file_not_calibrated(feetech_hand, tmp_path, monkeypatch):
    hand = feetech_hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    motor = hand.config.joint_to_motor_map[THUMB]
    monkeypatch.setattr(calibration_routine, "_disagreements",   # no two attempts agree on its travel
                        lambda *a: [{"motor": motor, "stop": "travel", "joint": THUMB, "diff_deg": 9.0}])
    thumb = Thumb(hand)
    with pytest.raises(CalibrationNotConfirmed) as raised:
        hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=thumb)
    assert raised.value.report["previous_kept"] is False and raised.value.report["marked_on_file"] is True
    assert "in its calibration file too" in str(raised.value)
    assert _file_doc(tmp_path)["calibrated"] is False and _reloaded(tmp_path) is False


def test_a_feetech_stop_before_any_step_keeps_the_file_as_it_is(feetech_hand, tmp_path):
    """Nothing re-zeroed yet (stopped in attempt 1's opening): the calibration from before still fits."""
    hand = feetech_hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    on_file = hand_calibration_file(tmp_path).read_text()
    thumb = Thumb(hand)

    def stop(event):
        thumb(event)
        if event["event"] == "fingers_opening":
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    assert thumb.names("calibration_not_saved")[0]["previous_kept"] is True
    assert hand_calibration_file(tmp_path).read_text() == on_file and hand.calibrated is True


def test_a_feetech_stop_right_after_the_first_offset_marks_its_file_not_calibrated(feetech_hand, tmp_path):
    """The offset is re-zeroed at the start of a motor's first drive, before its step ends: a Stop
    landing then already leaves the old limits in another frame."""
    hand = feetech_hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    client, thumb = hand.motor_client, Thumb(hand)
    real = client.calibrate_offset

    def offset(*a, **k):                                  # the first re-zero, then the Stop
        ok = real(*a, **k)
        hand._task_stop_event.set()
        return ok

    client.calibrate_offset = offset
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=thumb)
    hand._task_stop_event.clear()
    assert not thumb.names("step_done")                   # stopped inside the first step
    said = thumb.names("calibration_not_saved")[0]
    assert said["previous_kept"] is False and said["marked_on_file"] is True
    assert _file_doc(tmp_path)["calibrated"] is False and _reloaded(tmp_path) is False
    assert client.calibrate_offset is offset              # the routine's own wrap is gone


@pytest.mark.parametrize("family", ["dynamixel", "feetech"])
def test_an_exception_in_attempt_two_puts_the_calibration_back(family, hand, feetech_hand, tmp_path, monkeypatch):
    """A bus error inside an attempt: the calibration from before is back in force in memory, and on
    Feetech (offsets re-zeroed) marked not calibrated in its file; on Dynamixel the file is as it was."""
    hand = feetech_hand if family == "feetech" else hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)
    path = hand_calibration_file(tmp_path)
    on_file = path.read_text()
    before = {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()}
    real, calls = calibration_routine._drive_calibration, [0]

    def drive(*a, **k):
        calls[0] += 1
        if calls[0] == 2:
            raise OSError("no status packet")
        return real(*a, **k)

    monkeypatch.setattr(calibration_routine, "_drive_calibration", drive)
    with pytest.raises(OSError, match="no status packet"):
        hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=Thumb(hand))
    assert {m: list(v) for m, v in hand.calibration.motor_limits_dict.items()} == before
    if family == "feetech":
        assert hand.calibrated is False and _file_doc(tmp_path)["calibrated"] is False
    else:
        assert hand.calibrated is True and path.read_text() == on_file


def test_a_never_calibrated_feetech_hand_gets_no_stub_file(feetech_hand, tmp_path):
    """Nothing calibrated on file to mark: no stub is written (a later calibration would keep it as
    its previous one)."""
    hand = feetech_hand
    path = hand_calibration_file(tmp_path)
    existed = path.exists() and path.read_text()
    thumb = Thumb(hand)

    def stop(event):
        thumb(event)
        if event["event"] == "step_done":
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    assert (path.exists() and path.read_text()) == existed
    assert thumb.names("calibration_not_saved")[0]["marked_on_file"] is True    # it reads not calibrated


def test_a_file_that_cannot_be_marked_is_said_honestly(feetech_hand, tmp_path, monkeypatch):
    hand = feetech_hand
    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True)

    def refuse(values):
        raise OSError("read-only file system")

    monkeypatch.setattr(hand, "_update_calibration_file", refuse)
    thumb = Thumb(hand)

    def stop(event):
        thumb(event)
        if event["event"] == "step_done" and thumb.attempt == 2:
            hand._task_stop_event.set()

    hand.calibrate(joints=[THUMB, "index_mcp"], persist=True, confirm=True, progress_callback=stop)
    hand._task_stop_event.clear()
    said = thumb.names("calibration_not_saved")[0]
    assert said["marked_on_file"] is False
    assert "could not be marked" in said["message"] and "too" not in said["message"]
    assert hand.calibrated is False


def test_a_stop_between_opening_groups_energises_nothing_more(hand):
    """Stop / E-STOP after the thumb's tip opened: no motor of the next group gets its torque."""
    enabled, real_on = [], hand.enable_torque
    groups = calibration_routine._opening_groups(hand)
    first = {hand.config.joint_to_motor_map[j] for j in groups[0]}
    stop = [False]

    def enable(motor_ids=None):
        enabled.extend(motor_ids or hand.config.motor_ids)
        return real_on(motor_ids)

    def disable(motor_ids=None, real_off=hand.disable_torque):
        if set(motor_ids or []) == first:
            stop[0] = True                          # the first group let go: the Stop comes now
        return real_off(motor_ids)

    hand.enable_torque, hand.disable_torque = enable, disable
    _flex_the_fingers(hand)
    assert calibration_routine._open_fingers(hand, progress_callback=None, should_stop=lambda: stop[0]) is False
    assert set(enabled) == first
    assert not any(hand.motor_client._torque_enabled.values())


def test_the_config_decides_when_the_caller_does_not(hand):
    import dataclasses

    thumb = Thumb(hand)
    _run(hand, thumb)
    assert not thumb.names("calibration_attempt_started")          # one plain attempt by default

    hand.config = dataclasses.replace(hand.config, calibration_confirm=True)
    thumb = Thumb(hand)
    _run(hand, thumb)
    assert [e["attempt"] for e in thumb.names("calibration_attempt_started")] == [1, 2]


# ---------------------------------------------------------------------------
# the fingers are opened before any thumb joint is driven
# ---------------------------------------------------------------------------


def _flex_the_fingers(hand):
    """A photo run's last pose: every finger flexion motor well into its flex travel."""
    for joint in calibration_routine._finger_opening_joints(hand):
        motor = hand.config.joint_to_motor_map[joint]
        hand.motor_client._pos[motor] = 0.9 * calibration_routine._direction_sign(hand, joint, FLEX)


def test_flexed_fingers_stop_the_thumb_short_unless_opened_first(hand, monkeypatch):
    thumb = Thumb(hand, by_fingers=True)
    _flex_the_fingers(hand)
    monkeypatch.setattr(calibration_routine, "_open_fingers", lambda *a, **k: True)
    calibration_routine.run_calibration(hand, joints=[THUMB], persist=False, progress_callback=thumb)
    assert _upper_deg(hand) == pytest.approx(np.degrees(0.2), abs=0.5)   # the stall, read as the stop


def test_the_fingers_are_opened_before_the_first_thumb_drive(hand):
    thumb = Thumb(hand, by_fingers=True)
    _flex_the_fingers(hand)
    calibration_routine.run_calibration(hand, joints=[THUMB], persist=False, progress_callback=thumb)

    kinds = [e["event"] for e in thumb.events]
    assert kinds.index("fingers_opening") < kinds.index("step_started")
    groups = thumb.names("fingers_opening")[0]["groups"]
    assert groups[0] == ["thumb_mcp", "thumb_dip"], "the thumb's tip uncurled first"
    assert all(j.endswith("_mcp") for j in groups[1]) and all(j.endswith("_pip") for j in groups[2])
    assert max(len(g) for g in groups) <= 4
    opened = thumb.names("fingers_opened")[0]
    assert "index_mcp" in opened["joints"] and not {"thumb_cmc", "thumb_abd", "wrist"} & set(opened["joints"])
    assert not any(j.endswith("_abd") for j in opened["joints"])
    for joint in opened["joints"]:                 # every joint at its extend stop, then let go
        motor = hand.config.joint_to_motor_map[joint]
        extend = calibration_routine._direction_sign(hand, joint, EXTEND)
        assert hand.motor_client._pos[motor] == pytest.approx(extend * 1.0)
    assert _upper_deg(hand) == pytest.approx(np.degrees(1.0), abs=0.2)


def test_no_thumb_step_no_opening(hand):
    thumb = Thumb(hand)
    calibration_routine.run_calibration(hand, joints=["index_mcp"], persist=False, progress_callback=thumb)
    assert not thumb.names("fingers_opening")


def test_a_manual_run_opens_nothing(hand):
    thumb = Thumb(hand)
    calibration_routine.run_calibration(
        hand, joints=[THUMB], persist=False, progress_callback=thumb, manual=True,
        prompt_callback=lambda prompt: "skip")
    assert not thumb.names("fingers_opening")


def test_the_opening_drives_at_most_four_motors_at_once_at_half_current(hand, monkeypatch):
    on, most, currents = set(), [0], []
    real_on, real_off, real_cur = hand.enable_torque, hand.disable_torque, hand.set_max_current

    def enable(motor_ids=None):
        on.update(motor_ids or hand.config.motor_ids)
        most[0] = max(most[0], len(on))
        return real_on(motor_ids)

    def disable(motor_ids=None):
        on.difference_update(motor_ids or hand.config.motor_ids)
        return real_off(motor_ids)

    monkeypatch.setattr(hand, "enable_torque", enable)
    monkeypatch.setattr(hand, "disable_torque", disable)
    monkeypatch.setattr(hand, "set_max_current", lambda c: (currents.append(c), real_cur(c))[1])
    _flex_the_fingers(hand)
    assert calibration_routine._open_fingers(hand, progress_callback=None, should_stop=lambda: False)
    assert most[0] <= 4 and not on
    drive = calibration_routine._drive_currents(hand)
    assert currents[-1] == [calibration_routine.OPEN_CURRENT_FRACTION * drive[m] for m in hand.config.motor_ids]


# ---------------------------------------------------------------------------
# what counts as agreeing
# ---------------------------------------------------------------------------


def _stub(offsets=False, multi_turn=True):
    from types import SimpleNamespace
    return SimpleNamespace(
        config=SimpleNamespace(motor_to_joint_dict={1: "thumb_cmc", 2: "wrist"}),
        motor_client=SimpleNamespace(requires_offset_calibration=offsets, supports_multi_turn=multi_turn))


def _attempt(stops):
    return {"stops": stops, "travel": {}}


def test_a_turn_lost_inside_an_attempt_is_a_disagreement_though_its_stops_agree_modulo_a_turn():
    a = _attempt({1: [0.0, 1.0]})
    b = _attempt({1: [0.0, 1.0 + 2 * np.pi]})
    found = calibration_routine._disagreements(_stub(), a, b, 2.5)
    assert [(d["stop"], round(d["diff_deg"])) for d in found] == [("travel", 360)]


def test_on_a_family_that_re_zeroes_its_offsets_the_travel_is_compared():
    shifted = _attempt({1: [0.5, 1.5]})                            # a new frame, the same travel
    assert not calibration_routine._disagreements(_stub(offsets=True), _attempt({1: [0.0, 1.0]}), shifted, 2.5)
    short = _attempt({1: [0.5, 1.3]})
    found = calibration_routine._disagreements(_stub(offsets=True), _attempt({1: [0.0, 1.0]}), short, 2.5)
    assert [d["stop"] for d in found] == ["travel"]
    report = calibration_routine._failure_report(_stub(offsets=True), [_attempt({1: [0.0, 1.0]}), short], 2.5)
    report["previous_kept"] = False
    message = calibration_routine._failure_message(report)
    assert "no longer fits them" in message and "is kept" not in message


@pytest.mark.parametrize("multi_turn", [True, False])
def test_the_wrist_never_decides(multi_turn):
    """A later attempt skips a calibrated wrist; a multi-turn wrist is not compared at all."""
    a = _attempt({1: [0.0, 1.0], 2: [0.0, 3.0]})
    skipped = _attempt({1: [0.0, 1.0]})
    assert not calibration_routine._disagreements(_stub(multi_turn=multi_turn), a, skipped, 2.5)
    moved = _attempt({1: [0.0, 1.0], 2: [0.0, 3.5]})
    found = calibration_routine._disagreements(_stub(multi_turn=multi_turn), a, moved, 2.5)
    assert bool(found) is (not multi_turn)
