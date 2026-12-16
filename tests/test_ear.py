import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "detector"))

from ear import CONSEC_FRAMES, DrowsinessMonitor, eye_aspect_ratio, mean_ear  # noqa: E402


def eye(height: float, width: float = 30.0):
    """Six landmarks p1..p6 for an eye of the given lid opening (pixels)."""
    h = height / 2
    return [(0, 0), (10, -h), (20, -h), (width, 0), (20, h), (10, h)]


def test_open_eye_ear():
    # (8 + 8) / (2 * 30) = 0.2667
    assert eye_aspect_ratio(eye(8)) == pytest.approx(16 / 60)


def test_closed_eye_is_below_threshold():
    assert eye_aspect_ratio(eye(2)) < 0.25


def test_bad_input():
    with pytest.raises(ValueError):
        eye_aspect_ratio(eye(8)[:5])


def test_mean_ear_uses_both_eyes():
    pts = [(0, 0)] * 68
    pts[36:42] = eye(8)
    pts[42:48] = [(x + 100, y) for x, y in eye(4)]
    assert mean_ear(pts) == pytest.approx((16 / 60 + 8 / 60) / 2)


def test_alarm_after_exactly_48_low_frames():
    m = DrowsinessMonitor()
    states = [m.update(0.1) for _ in range(CONSEC_FRAMES)]
    assert states[:-1] == [False] * (CONSEC_FRAMES - 1)
    assert states[-1] is True


def test_open_eyes_or_lost_face_reset_the_count():
    m = DrowsinessMonitor()
    for _ in range(CONSEC_FRAMES - 1):
        m.update(0.1)
    assert m.update(0.3) is False
    assert m.counter == 0
    for _ in range(10):
        m.update(0.1)
    m.update(None)
    assert m.counter == 0
