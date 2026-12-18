from dataclasses import replace
import json

import pytest

from f1tenth_section_switch.camera_core import CameraAdapter, CameraConfig, CameraFrame, CameraResult
from f1tenth_section_switch.core import CameraReason, LaneState


def frame(stamp=1_000_000_000, lane=LaneState.BOTH, path='VALID_PATH', normalized=.4):
    return CameraFrame(stamp, 'bev_optical', lane, path, normalized)


def test_bounded_steering_keeps_vehicle_sign_radians_and_source_stamp():
    adapter = CameraAdapter(CameraConfig(speed=.42, steering_max_rad=.30))
    image = frame(normalized=.75)
    assert adapter.update(image, 1., image.stamp_ns)
    result = adapter.command(1.03, 1_030_000_000)
    assert result.reason == CameraReason.TRACKING
    assert result.lane == LaneState.BOTH and result.stamp_ns == image.stamp_ns
    assert result.command.speed == pytest.approx(.42)
    assert result.command.steer == pytest.approx(-.225)
    assert CameraResult.decode(result.encode(1_030_000_000)) == (1_030_000_000, result)


def test_matched_estimated_requires_its_own_steering():
    adapter = CameraAdapter()
    assert adapter.update(frame(normalized=-1.), 1., 1_000_000_000)
    assert adapter.command(1., 1_000_000_000).command.steer == .35
    assert adapter.update(frame(1_050_000_000, LaneState.ESTIMATED, normalized=.5), 1.05, 1_050_000_000)
    result = adapter.command(1.06, 1_060_000_000)
    assert result.lane == LaneState.ESTIMATED and result.command.steer == pytest.approx(-.175)
    assert adapter.update(frame(1_100_000_000, LaneState.ESTIMATED, normalized=None), 1.10, 1_100_000_000)
    assert adapter.command(1.11, 1_110_000_000).reason == CameraReason.INVALID_STEERING


@pytest.mark.parametrize('lane,path,steering,reason', [
    (LaneState.BOTH, 'INVALID_PATH', None, CameraReason.INVALID_PATH),
    (LaneState.BOTH, 'SAFETY_STOP', None, CameraReason.SAFETY_STOP),
    (LaneState.LOST, 'INVALID_PATH', None, CameraReason.NO_LANE),
    (LaneState.LOST, 'INVALID_PATH', .3, CameraReason.INVALID_PATH),
    (LaneState.LOST, 'VALID_PATH', .3, CameraReason.INVALID_PATH),
])
def test_stop_reasons_never_reuse_previous_steering(lane, path, steering, reason):
    adapter = CameraAdapter()
    assert adapter.update(frame(), 1., 1_000_000_000)
    assert adapter.update(frame(1_050_000_000, lane, path, steering), 1.05, 1_050_000_000)
    result = adapter.command(1.06, 1_060_000_000)
    assert result.reason == reason
    assert result.command.speed == result.command.steer == 0.


def test_old_duplicate_delayed_and_reordered_frames_do_not_refresh_command():
    adapter = CameraAdapter()
    assert adapter.update(frame(), 1., 1_000_000_000)
    for stamp, now in [(1_000_000_000, 1.05), (999_000_000, 1.06), (1_010_000_000, 1.4)]:
        assert not adapter.update(frame(stamp, normalized=-.8), now, round(now * 1e9))
    assert adapter.command(1.201, 1_201_000_000).reason == CameraReason.STALE
    assert adapter.command(1.20, 1_250_000_000).command.speed == 0


@pytest.mark.parametrize('bad_steering', [float('nan'), float('inf'), -1.01, '0.5', True])
def test_bad_steering_clears_valid_command(bad_steering):
    adapter = CameraAdapter()
    assert adapter.update(frame(), 1., 1_000_000_000)
    assert adapter.update(frame(1_040_000_000, normalized=bad_steering), 1.04, 1_040_000_000)
    result = adapter.command(1.05, 1_050_000_000)
    assert result.reason == CameraReason.INVALID_STEERING and result.command.speed == 0


def test_path_or_steering_can_never_be_joined_as_separate_frame_messages():
    status_only = {'stamp_ns': 1_000_000_000, 'frame_id': 'image', 'lane': 'BOTH_LANES', 'path': 'VALID_PATH'}
    steering_only = {'stamp_ns': 1_001_000_000, 'frame_id': 'image', 'normalized': .5}
    with pytest.raises(TypeError):
        CameraFrame.decode(json.dumps(steering_only))
    adapter = CameraAdapter()
    assert adapter.update(CameraFrame.decode(json.dumps(status_only)), 1., 1_000_000_000)
    assert adapter.command(1.01, 1_010_000_000).reason == CameraReason.INVALID_STEERING


def test_mismatched_frame_identity_and_invalid_stop_contract():
    adapter = CameraAdapter()
    assert adapter.update(frame(), 1., 1_000_000_000)
    assert adapter.update(replace(frame(1_050_000_000), frame_id='other'), 1.05, 1_050_000_000)
    assert adapter.command(1.06, 1_060_000_000).reason == CameraReason.INVALID_FRAME
    with pytest.raises(ValueError):
        CameraResult.decode(CameraResult(CameraReason.NO_LANE, lane=LaneState.LOST).encode(1_000_000_000))
