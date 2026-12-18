"""The fast path requires current paired evidence spanning the steering target."""
import cv2
import numpy as np
import pytest

from camera_perception import corner_lane as lane


def test_path_must_be_long_and_span_target_and_near_field():
    assert lane.strong_path_covers_target([(y, 220, 720) for y in range(574, 243, -15)])
    assert not lane.strong_path_covers_target([])
    assert lane.strong_path_covers_target([(y, 220, 720) for y in range(574, 400, -15)])
    assert not lane.strong_path_covers_target([(y, 220, 720) for y in range(574, 425, -15)])
    assert not lane.strong_path_covers_target([(y, 220, 720) for y in range(490, 200, -15)])


@pytest.mark.parametrize('top', [180, 400])
def test_bright_pair_skips_dim_recovery_and_matches_full_detection(monkeypatch, top):
    image = np.zeros((600, 960, 3), np.uint8)
    for x in (220, 720):
        cv2.rectangle(image, (x - 7, top), (x + 7, 599), (0, 110, 110), -1)
    full = lane.detect_corner(image, draw=False, strong_first=False)
    original = lane._detect_tape
    calls = []
    def spy(*args, **kwargs):
        calls.append(kwargs.get('recover_dim', True))
        return original(*args, **kwargs)
    monkeypatch.setattr(lane, '_detect_tape', spy)
    tracker = lane.CornerWidthTracker()
    result = lane.detect_corner(image, tracker, 1., draw=False)
    assert result[1:3] == full[1:3]
    assert result[2] == 'BOTH_LANES'
    assert calls == [False]
    assert tracker.stamp == 1.


def test_missing_pair_still_runs_full_recovery_and_never_reuses_old_path(monkeypatch):
    original = lane._detect_tape
    calls = []
    def spy(*args, **kwargs):
        calls.append(kwargs.get('recover_dim', True))
        return original(*args, **kwargs)
    monkeypatch.setattr(lane, '_detect_tape', spy)
    result = lane.detect_corner(np.zeros((600, 960, 3), np.uint8), draw=False)
    assert calls == [False, True]
    assert result[1:3] == ([], 'NO_LANE')
