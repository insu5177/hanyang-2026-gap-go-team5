"""Bent paths require two current boundaries and retain steering symmetry."""
import cv2
import numpy as np
import pytest

from camera_perception.corner_path import center_curve
from camera_perception.corner_target import CornerDriveCommand


def corner_mask():
    mask = np.zeros((600, 1440), np.uint8)
    cv2.polylines(mask, [np.int32([(420, 599), (420, 440), (0, 440)])], False, 255, 12)
    cv2.polylines(mask, [np.int32([(1020, 599), (1020, 180), (0, 180)])], False, 255, 12)
    return mask


def test_left_corner_follows_current_corridor_around_bend():
    mask = corner_mask()
    route, detail = center_curve(mask, np.full_like(mask, 255), (420, 574), (1020, 574))
    assert detail['reason'] == 'ok'
    assert len(route) >= 8
    assert route[-1][0] < route[0][0] - 80
    corridor = np.zeros_like(mask)
    polygon = np.int32([(420, 599), (1020, 599), (1020, 180), (0, 180), (0, 440), (420, 440)])
    cv2.fillPoly(corridor, [polygon], 255)
    assert all(corridor[y, x] for x, y in route)
    command = CornerDriveCommand(.3, .35)
    speed, angle = command.update([(x - 240, y) for x, y in route], 'CORNER_PATH', 1., 1.1)
    assert 0 < speed < .3
    assert 0 < angle <= .35


def test_mirrored_corner_commands_right_turn():
    mask = corner_mask()[:, ::-1].copy()
    route, _ = center_curve(mask, np.full_like(mask, 255), (419, 574), (1019, 574))
    assert route and route[-1][0] > route[0][0] + 80
    speed, angle = CornerDriveCommand(.3, .35).update(
        [(x - 240, y) for x, y in route], 'CORNER_PATH', 1., 1.1,
    )
    assert 0 < speed < .3 and -.35 <= angle < 0


@pytest.mark.parametrize('kind', ['empty', 'single_boundary', 'merged_patch'])
def test_missing_independent_boundaries_do_not_create_path(kind):
    mask = np.zeros((600, 1440), np.uint8)
    if kind == 'single_boundary':
        cv2.line(mask, (420, 599), (420, 0), 255, 12)
    elif kind == 'merged_patch':
        mask[:] = 255
    route, _ = center_curve(mask, np.full_like(mask, 255), (420, 574), (1020, 574))
    assert not route


def test_corner_command_rejects_short_discontinuous_and_nonfinite_paths():
    command = CornerDriveCommand(.3, .35)
    for route in ([(480, 574)] * 8, [(480, 574), (0, 300)] * 4,
                  [(float('nan'), 400)] * 8, [(480, 570)] * 2):
        assert command.update(route, 'CORNER_PATH', 1., 1.1) == (0., 0.)
    assert command.update([(480, 574)] * 8, 'CORNER_PATH', 1., 7.) == (0., 0.)


def test_wide_detector_emits_corner_mode_and_can_disable_geometry():
    from camera_perception.corner_lane import detect_wide_corner
    mask = corner_mask()
    image = np.zeros((600, 1440, 3), np.uint8)
    image[mask != 0] = (0, 110, 110)
    result = detect_wide_corner(image, draw=False)
    assert result[2] == 'CORNER_PATH' and len(result[1]) >= 8
    assert detect_wide_corner(image, draw=False, corner_geometry=False)[2] != 'CORNER_PATH'


def test_straight_detector_preserves_existing_path():
    from camera_perception.corner_lane import detect_wide_corner
    image = np.zeros((600, 1440, 3), np.uint8)
    for x in (460, 980):
        cv2.line(image, (x, 599), (x, 150), (0, 110, 110), 12)
    old = detect_wide_corner(image, draw=False, corner_geometry=False)
    new = detect_wide_corner(image, draw=False)
    assert old[1:3] == new[1:3] and new[2] == 'BOTH_LANES'



def test_curve_has_bounded_local_horizon_and_uniform_spacing():
    mask = corner_mask()
    route, _ = center_curve(mask, np.full_like(mask, 255), (420, 574), (1020, 574))
    steps = np.linalg.norm(np.diff(np.array(route), axis=0), axis=1)
    assert len(route) == 21
    assert np.all((steps >= 10) & (steps <= 14))
    assert steps.sum() <= 250
