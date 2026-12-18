"""Exercise the observed low-light failure and conservative path acceptance."""
import cv2
import numpy as np

from camera_perception.yellow_recovery import YellowRecovery, clean_mask, yellow_mask


def road(value=38, shift=0):
    hsv = np.zeros((600, 960, 3), np.uint8)
    hsv[:] = (25, 20, 15)
    for x in (220 + shift, 720 + shift):
        hsv[:, max(0, x - 8):min(960, x + 8)] = (28, 110, value)
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def test_dark_tape_produces_current_paired_path_only_at_30():
    detector = YellowRecovery()
    result = detector.update(road(), 1.)
    assert result.threshold == 30 and result.mode == 'BOTH_LANES'
    assert len(result.centers) >= 10
    assert all(abs(x - 469.5) < 2 for x, _ in result.centers)
    lost = detector.update(np.zeros((600, 960, 3), np.uint8), 1.1)
    assert lost.centers and lost.mode == 'ESTIMATED' and lost.evidence == 'predicted'
    assert lost.speed_scale == .3
    assert not detector.update(np.zeros((600, 960, 3), np.uint8), 1.31).centers


def test_strong_evidence_wins_without_dim_retry():
    result = YellowRecovery().update(road(180), 1.)
    assert result.threshold == 120


def test_uniform_beige_and_broad_patches_never_certify_a_path():
    hsv = np.full((600, 960, 3), (25, 70, 150), np.uint8)
    image = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    assert not YellowRecovery().update(image, 1.).centers
    image = np.zeros((600, 960, 3), np.uint8)
    cv2.rectangle(image, (100, 0), (340, 599), (0, 100, 100), -1)
    cv2.rectangle(image, (600, 0), (840, 599), (0, 100, 100), -1)
    assert not np.any(clean_mask(image, yellow_mask(image, 30), dim=True))


def test_duplicate_and_nonfinite_stamps_do_not_refresh_path():
    detector = YellowRecovery()
    assert detector.update(road(), 1.).centers
    assert not detector.update(road(), 1.).centers
    assert not detector.update(road(), float('nan')).centers
    assert detector.update(road(), 1.1).centers


def test_abrupt_target_change_is_rejected():
    detector = YellowRecovery()
    assert detector.update(road(), 1.).centers
    result = detector.update(road(shift=160), 1.1)
    assert not result.centers and result.mode == 'jump_rejected'


def test_callback_and_upstream_filter_preserve_dim_tape():
    # Execute the real callback and filter with ROS transport replaced, as in replay.
    import ast
    from pathlib import Path
    import sys
    from types import SimpleNamespace

    root = Path(__file__).resolve().parents[3]
    sys.path.insert(0, str(root / 'tools'))
    from replay_yellow_recovery import legacy_detector

    path = root / 'src/f1tenth_section_switch/f1tenth_section_switch/yellow_filter.py'
    source = ast.parse(path.read_text())
    fn = next(n for n in source.body if isinstance(n, ast.FunctionDef) and n.name == 'keep_yellow')
    env = {'cv2': cv2, 'yellow_mask': yellow_mask}
    exec(compile(ast.Module(body=[fn], type_ignores=[]), '<upstream filter>', 'exec'), env)
    original = road()
    assert not np.any(env['keep_yellow'](original))
    preserved = env['keep_yellow'](original, preserve_dim=True)
    assert np.any(preserved)
    node, _ = legacy_detector()
    node.yellow_recovery = YellowRecovery()
    header = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0))
    node.callback(SimpleNamespace(image=preserved, header=header))
    _, points, mode = node.output
    assert mode == 'BOTH_LANES' and len(points) >= 10
    node.callback(SimpleNamespace(image=np.zeros_like(preserved), header=SimpleNamespace(
        stamp=SimpleNamespace(sec=1, nanosec=100_000_000))))
    assert node.output[1] and node.output[2] == 'ESTIMATED'


def test_v20_recovers_current_dark_tape_without_history():
    result = YellowRecovery().update(road(25), 1.)
    assert result.mode == 'BOTH_LANES' and result.threshold == 20
    assert result.evidence == 'paired' and result.speed_scale < 1.


def test_single_boundary_requires_recent_width_and_expires_without_pairs():
    detector = YellowRecovery()
    single = road()
    single[:, 700:] = (0, 0, 0)
    assert not detector.update(single, 1.).centers
    assert detector.update(road(), 1.1).mode == 'BOTH_LANES'
    for i in range(1, 20):
        result = detector.update(single, 1.1 + i * .1)
        assert result.mode == 'ESTIMATED' and result.evidence == 'single'
        assert result.speed_scale == .5
    # Single observations cannot renew width calibration indefinitely.
    result = detector.update(single, 3.2)
    assert result.evidence == 'predicted'
    assert detector.update(single, 3.3).evidence == 'reacquired'
    for i in range(34, 71):
        result = detector.update(single, i / 10)
        assert result.evidence == 'reacquired'
    assert detector.update(single, 7.2).evidence == 'predicted'
    assert not detector.update(single, 7.4).centers


def test_predictions_do_not_renew_their_own_age_or_bridge_camera_gaps():
    detector = YellowRecovery()
    detector.update(road(), 1.)
    blank = np.zeros((600, 960, 3), np.uint8)
    assert detector.update(blank, 1.1).evidence == 'predicted'
    assert detector.update(blank, 1.2).evidence == 'predicted'
    assert not detector.update(blank, 1.31).centers
    assert not detector.update(blank, 2.).centers


def test_local_contrast_rejects_uniform_dim_yellow_floor():
    hsv = np.full((600, 960, 3), (28, 110, 25), np.uint8)
    assert not YellowRecovery().update(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), 1.).centers


def test_candidate_crops_preserve_full_image_contrast_decisions():
    from camera_perception.yellow_recovery import yellow_contrast
    rng = np.random.default_rng(42)
    image = rng.integers(0, 80, (100, 240, 3), dtype=np.uint8)
    candidates = np.zeros((100, 240), np.uint8)
    candidates[:, 0:6] = 255
    candidates[:, 115:124] = 255
    candidates[:, 235:] = 255
    full = yellow_contrast(image)
    cropped = yellow_contrast(image, candidates)
    assert np.array_equal(full[candidates > 0], cropped[candidates > 0])


def test_scattered_floor_speckles_cannot_form_a_continuous_lane():
    hsv = np.full((600, 960, 3), (25, 20, 15), np.uint8)
    for y in range(30, 600, 60):
        for x in (220, 720):
            hsv[y-3:y+4, x-3:x+4] = (28, 80, 25)
    result = YellowRecovery().update(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR), 1.)
    assert result.centers == []


def test_normal_offset_follows_a_sloped_observed_boundary():
    from camera_perception.yellow_recovery import normal_centers
    fit = np.array([0., -.5, 600.])
    centers = normal_centers(fit, 170, 470, 0, 400., (600, 960))
    assert centers
    # Normal distance to x + .5*y - 600 = 0 is exactly half the width.
    for x, y in centers:
        assert abs((x + .5 * y - 600) / np.hypot(1., .5) - 200.) < 1e-6


def test_global_current_boundary_does_not_bootstrap_a_missing_width():
    detector = YellowRecovery()
    one = road(25)
    one[:, 700:] = 0
    for i in range(10):
        assert not detector.update(one, 1. + i * .1).centers
