"""Unit tests for the OpenCV line detection pipeline."""

import numpy as np

from line_follower_sim.line_detector_node import detect_line_in_frame


def _make_synthetic_frame(line_x_center: int | None, width: int = 320, height: int = 240) -> np.ndarray:
    """Create a white floor BGR image optionally containing a 36px-wide vertical black line."""
    img = np.full((height, width, 3), 245, dtype=np.uint8)
    if line_x_center is not None:
        half_bar = 18
        x0 = max(0, line_x_center - half_bar)
        x1 = min(width, line_x_center + half_bar)
        img[:, x0:x1] = (15, 15, 18)
    return img


def test_centered_line_zero_error():
    frame = _make_synthetic_frame(160)
    res = detect_line_in_frame(frame)
    assert res.detected is True
    assert abs(res.normalized_error) < 0.02
    assert res.centroid_x in (159, 160)


def test_left_shifted_line_negative_error():
    frame = _make_synthetic_frame(80)
    res = detect_line_in_frame(frame)
    assert res.detected is True
    assert -0.55 <= res.normalized_error <= -0.45


def test_right_shifted_line_positive_error():
    frame = _make_synthetic_frame(240)
    res = detect_line_in_frame(frame)
    assert res.detected is True
    assert 0.45 <= res.normalized_error <= 0.55


def test_blank_white_gap_reports_lost():
    frame = _make_synthetic_frame(None)
    res = detect_line_in_frame(frame)
    assert res.detected is False
    assert res.normalized_error == 0.0
    assert res.centroid_x is None


def test_light_blue_label_ignored():
    """Ensure faint blue courtyard labels (similar to track_generator.py) do not trigger false lines."""
    frame = _make_synthetic_frame(None)
    # BGR for RGB(95, 130, 175) -> gray intensity ~124 > dark_threshold=95
    frame[140:190, 60:200] = (175, 130, 95)
    res = detect_line_in_frame(frame)
    assert res.detected is False
