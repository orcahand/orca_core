"""Motor reads through a bus dropout (hw.Hand.sample)."""
import pytest

from hand_study import hw


def test_a_motor_read_without_a_position_is_read_again(monkeypatch):
    """28 Nov: a bus dropout answered None for a position and the check ended in a TypeError."""
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)
    good = [{"id": 1, "joint": "wrist", "position": 1.0, "current_ma": 10.0, "temp_c": 30.0, "hw_error": 0}]
    bad = [{**good[0], "position": None}]
    reads = [bad, bad, good, good, good, good, good]
    hand = hw.Hand(type("S", (), {"get": lambda self, topic: {}})())
    hand.motors = lambda: {"motors": reads.pop(0)}
    hand.estimate = lambda: {"wrist": 1.0}
    s = hand.sample(n=5)
    assert s["motor_pos"] == [1.0] and not reads
    hand.motors = lambda: {"motors": bad}
    with pytest.raises(hw.ApiError, match="motors 1"):
        hand.sample(n=1)
