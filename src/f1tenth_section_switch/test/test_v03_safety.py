import math

import numpy as np
import pytest

from f1tenth_section_switch.core import (
    CameraReason, Command, Config, Evidence, LaneState, ScanView, Selector, path_blockage, scan_view,
)
from f1tenth_section_switch.scan_guard import BeamCoverage
from f1tenth_section_switch.v14.gap_controller import GapController
from f1tenth_section_switch.v14.v14_path_gate_logic_v03 import V14PathSelector
from f1tenth_section_switch.v14.v14_ros2_core import V14ROS2Core


@pytest.mark.parametrize(('front', 'shield', 'expected'), [
    (2.0, False, .425), (.65, False, .425), (.30, False, 0.0), (2.0, True, 0.0),
])
def test_joystick_speed_scaling_preserves_sac_stop(front, shield, expected, monkeypatch):
    model = V14ROS2Core(dict(v_max=20., lf=.15875, lr=.17145, width=.31, length=.58))
    model.last_scan = np.full(1080, front)
    model.wall_cmd = (0., 1.)
    monkeypatch.setattr(model.risk, '_risk', lambda _: {
        'shield': shield, 'margin': 1., 'clearance': front,
    })
    action = [0., 2. * math.sqrt(.15 / model.vmax) - 1.]
    decoded = model.decode_action(action, commit=False, speed_scale=.85 / .30)
    assert decoded['v4_applied_target_mps'] == pytest.approx(expected)
    if front == .65:
        action[1] = 2. * math.sqrt(.30 / model.vmax) - 1.
        decoded = model.decode_action(action, commit=False, speed_scale=.85 / .30)
        assert decoded['v4_applied_target_mps'] == .50


def test_high_speed_sac_gate_checks_the_full_candidate_speed():
    geometry = dict(lf=.15875, lr=.17145, width=.31, length=.58)
    selector = V14PathSelector(geometry, speed_eval_cap_mps=2.0)
    risk = selector._risk_for(np.full(1080, 5.0), .3, 0., 2.0)
    assert risk['speed'] == 2.0


@pytest.mark.parametrize('direction', [1., -1.])
def test_lidar_keeps_speed_when_a_larger_steering_angle_is_reachable(direction):
    selector = Selector(Config(car_front=.36, car_rear=.24, car_half_width=.175,
                               guard_margin=.02, reduce_lidar_speed_on_blockage=True))
    selector.scan = ScanView(True, 0, np.array([.60]), np.array([-.18 * direction]))
    assert path_blockage(selector.scan, 0., .7, selector.c) == 'COLLISION_GUARD'
    selector.last_steer = selector.estimated_steer = math.radians(6. * direction)

    output = selector.guarded_motion('RUN_LIDAR', .7, 0., .7, .05, 10.)

    assert (output.state, output.speed) == ('RUN_LIDAR', .7)
    assert math.degrees(output.steer) == pytest.approx(4. * direction)


def test_lidar_stops_when_the_current_steering_blocks_every_sweep_at_speed():
    selector = Selector(Config(car_front=.36, car_rear=.24, car_half_width=.175,
                               guard_margin=.02, reduce_lidar_speed_on_blockage=True))
    selector.scan = ScanView(True, 0, np.array([.60]), np.array([-.18]))
    assert path_blockage(selector.scan, math.radians(8.), .7, selector.c) is None

    output = selector.guarded_motion('RUN_LIDAR', .7, 0., .7, .05, 10.)

    assert (output.state, output.speed) == ('COLLISION_GUARD', 0.)


@pytest.mark.parametrize(('clearance', 'moving'), [(.4, True), (.2, False)])
def test_internal_gap_tries_reachable_left_arc_when_right_arc_stops(clearance, moving, monkeypatch):
    gap = GapController()
    gap.recover_steering = True
    distances = np.zeros_like(gap.steer_candidates)
    distances[gap.steer_candidates == math.radians(4.)] = clearance
    monkeypatch.setattr(gap, 'choose_gap_angle', lambda *_: (0., False))
    monkeypatch.setattr(gap, 'evaluate_arcs', lambda *_: (math.radians(-4.), distances))

    steer, speed = gap.step(np.full(181, 2.), -math.pi / 2, math.radians(1.))

    assert (speed > 0.) is moving
    if moving:
        assert steer == pytest.approx(math.radians(4.))
        assert speed <= .22


@pytest.mark.parametrize(('measured', 'expected_state'), [
    (.2, 'RUN_LIDAR_HOLD_STEER'), (.65, 'COLLISION_GUARD'),
])
def test_blocked_right_turn_can_keep_straight_at_verified_speed(measured, expected_state, monkeypatch):
    selector = Selector(Config(reduce_lidar_speed_on_blockage=True))
    selector.scan = ScanView(True, 0, np.empty(0), np.empty(0))
    monkeypatch.setattr(selector, 'steering_sweep_blockage', lambda desired, steer, speed, partial:
                        None if desired == steer == 0. and speed <= .5 else 'COLLISION_GUARD')

    result = selector.guarded_motion('RUN_LIDAR', .8, -.2, measured, .05, 10.)

    assert result.state == expected_state
    assert result.speed == (.5 if expected_state == 'RUN_LIDAR_HOLD_STEER' else 0.)


@pytest.mark.parametrize(('current_deg', 'point_y', 'expected_deg'), [
    (8., -.10, math.degrees(.35)), (8., .10, -8.),
    (-8., .10, -math.degrees(.35)), (-8., -.10, 8.),
    (0., -.10, 16.), (0., .10, -16.),
])
def test_collision_steers_away_from_the_hit_before_sending_forward_speed(current_deg, point_y, expected_deg):
    selector = Selector()
    selector.scan = ScanView(True, 0, np.array([.20]), np.array([point_y]))
    current = math.radians(current_deg)
    selector.last_steer = selector.estimated_steer = current
    target = math.radians(expected_deg)

    first = selector.guarded_motion('RUN_LIDAR', .8, current, .3, .05, 10.)
    second = selector.guarded_motion('RUN_LIDAR', .8, 0., .3, .05, 10.05)
    third = selector.guarded_motion('RUN_LIDAR', .8, current, .3, .05, 10.10)
    normal = selector.output('RUN_LIDAR', .8, current)

    assert first.state == second.state == third.state == 'COLLISION_GUARD'
    assert first.speed == 0.
    assert second.speed == third.speed == .4
    assert (first.steer, second.steer, third.steer) == pytest.approx((target, target, target))
    assert normal.speed == .8
    assert normal.steer == current


def test_collision_keeps_the_steer_until_thirty_five_clear_centimeters_have_passed():
    selector = Selector()
    blocked_scan = ScanView(True, 0, np.array([.20]), np.array([-.10]))
    clear_scan = ScanView(True, 0, np.empty(0), np.empty(0))
    selector.scan = blocked_scan
    heading = math.radians(16.)

    first = selector.guarded_motion('RUN_LIDAR', .8, 0., 0., .05, 10.)
    assert (first.state, first.speed, first.steer) == ('COLLISION_GUARD', 0., heading)
    selector.scan = clear_scan
    first_clear = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.05)
    assert (first_clear.state, first_clear.speed, first_clear.steer) == ('RUN_LIDAR_HOLD_STEER', .4, heading)
    selector.on_odom(0., 0., .4, 10.05)
    selector.on_odom(.04, 0., .4, 10.15)
    still_holding = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.15)
    assert still_holding.steer == heading

    selector.scan = blocked_scan
    reblocked = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.20)
    assert (reblocked.state, reblocked.speed, reblocked.steer) == ('COLLISION_GUARD', .4, heading)
    selector.on_odom(.06, 0., .4, 10.20)
    selector.scan = clear_scan
    selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.25)
    selector.on_odom(.10, 0., .4, 10.30)
    assert selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.30).steer == heading
    for time, x in [(10.45, .16), (10.60, .22), (10.75, .28), (10.89, .336), (11.07, .408)]:
        selector.on_odom(x, 0., .4, time)
        assert selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, time).steer == heading
    selector.on_odom(.416, 0., .4, 11.09)
    resumed = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 11.09)
    assert (resumed.state, resumed.speed) == ('RUN_LIDAR', .8)
    assert resumed.steer == pytest.approx(math.radians(11.))


def test_lidar_only_controller_stop_uses_the_same_escape_without_turning_twice():
    selector = Selector(Config(allow_lidar_without_camera=True), zero_as_clear=True)
    blocked_scan = ScanView(True, 0, np.array([.20]), np.array([-.10]))
    clear_scan = ScanView(True, 0, np.empty(0), np.empty(0))
    heading = math.radians(16.)

    def tick(time, scan, command_speed):
        selector.on_scan(scan, time)
        selector.on_odom(0., 0., 0., time)
        selector.on_cmd('lidar', Command(command_speed, 0.), time)
        return selector.tick(time)

    for time in (9.5, 9.6, 9.7, 9.8, 9.9):
        normal = tick(time, clear_scan, .8)
    assert normal.state == 'RUN_LIDAR'
    first = tick(10., blocked_scan, 0.)
    assert (first.state, first.speed, first.steer) == ('CONTROLLER_STOP', 0., heading)
    second = tick(10.05, blocked_scan, 0.)
    assert (second.state, second.speed, second.steer) == ('CONTROLLER_STOP', .4, heading)
    guarded = tick(10.10, blocked_scan, .8)
    assert (guarded.state, guarded.speed, guarded.steer) == ('COLLISION_GUARD', .4, heading)
    clear = tick(10.15, clear_scan, .8)
    assert (clear.state, clear.speed, clear.steer) == ('RUN_LIDAR_HOLD_STEER', .4, heading)


@pytest.mark.parametrize(('measured', 'expected_state', 'expected_speed'), [
    (.5, 'RUN_LIDAR_SPEED_LIMITED', 1.0),
    (1.25, 'PATH_BLOCKED', 0.0),
])
def test_lidar_speed_reduction_checks_braking_from_measured_speed(
    measured, expected_state, expected_speed, monkeypatch,
):
    selector = Selector(Config(speed_max=2., reduce_lidar_speed_on_blockage=True))
    checked = []

    def sweep(desired, steer, speed, allow_partial):
        checked.append(speed)
        return 'PATH_BLOCKED' if speed > 1.0 else None

    monkeypatch.setattr(selector, 'steering_sweep_blockage', sweep)
    output = selector.guarded_motion('RUN_LIDAR', 2., 0., measured, .05, 10.)
    assert output.state == expected_state and output.speed == expected_speed
    assert checked[0] == 2.0 and all(speed >= measured for speed in checked)


def test_lidar_speed_recovers_gradually_after_limiting_and_stops_if_path_blocks(monkeypatch):
    selector = Selector(Config(reduce_lidar_speed_on_blockage=True))
    safe_speed = .5
    monkeypatch.setattr(selector, 'steering_sweep_blockage', lambda *args:
                        'PATH_BLOCKED' if args[2] > safe_speed else None)
    limited = selector.guarded_motion('RUN_LIDAR', .8, 0., .2, .05, 10.)
    assert limited.state == 'RUN_LIDAR_SPEED_LIMITED'
    assert limited.speed == pytest.approx(.4)
    safe_speed = 1.
    recovered = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.05)
    assert recovered.state == 'RUN_LIDAR_SPEED_RECOVERY'
    assert recovered.speed == pytest.approx(.43)
    safe_speed = .3
    blocked = selector.guarded_motion('RUN_LIDAR', .8, 0., .4, .05, 10.10)
    assert blocked.state == 'PATH_BLOCKED'
    assert blocked.speed == 0.


def test_lidar_motor_speed_floor_is_checked_at_actual_commanded_speed(monkeypatch):
    selector = Selector(Config(speed_max=1.5, lidar_min_running_speed=1.,
                               reduce_lidar_speed_on_blockage=True))
    checked = []
    safe_speed = 1.

    def sweep(desired, steer, speed, allow_partial):
        checked.append(speed)
        return 'PATH_BLOCKED' if speed > safe_speed else None

    monkeypatch.setattr(selector, 'steering_sweep_blockage', sweep)
    assert selector.guarded_motion('RUN_LIDAR', .85, 0., .4, .05, 10.).speed == 1.
    assert checked == [1.]
    limited = selector.guarded_motion('RUN_LIDAR', 1.2, 0., .5, .05, 10.05)
    assert limited.state == 'RUN_LIDAR_SPEED_LIMITED' and limited.speed == 1.
    safe_speed = .95
    blocked = selector.guarded_motion('RUN_LIDAR', .85, 0., .5, .05, 10.1)
    assert blocked.state == 'PATH_BLOCKED' and blocked.speed == 0.
    assert selector.guarded_motion('RUN_LIDAR', 0., 0., 0., .05, 10.5).speed == 0.


def test_verified_slow_candidate_can_clear_an_existing_stop(monkeypatch):
    selector = Selector(Config(reduce_lidar_speed_on_blockage=True))
    safe_speed = 0.
    monkeypatch.setattr(selector, 'steering_sweep_blockage', lambda *args:
                        'PATH_UNOBSERVED' if args[2] > safe_speed else None)
    stopped = selector.guarded_motion('RUN_LIDAR', .8, 0., 0., .05, 10.)
    assert stopped.speed == 0.

    safe_speed = .5
    for now in (10.05, 10.10, 10.25):
        assert selector.guarded_motion('RUN_LIDAR', .8, 0., 0., .05, now).state == 'WAIT_CLEAR'
    restarted = selector.guarded_motion('RUN_LIDAR', .8, 0., 0., .05, 10.31)
    assert restarted.state == 'RUN_LIDAR_SPEED_LIMITED'
    assert restarted.speed == pytest.approx(.4)


def test_unknown_turn_can_use_verified_slower_straight_path_without_floor(monkeypatch):
    selector = Selector(Config(reduce_lidar_speed_on_blockage=True))
    monkeypatch.setattr(selector, 'steering_sweep_blockage', lambda desired, steer, speed, partial:
                        None if desired == steer == 0. and speed <= .5 else 'PATH_UNOBSERVED')
    result = selector.guarded_motion('RUN_LIDAR', .8, .1, 0., .05, 10.)
    assert result.state == 'RUN_LIDAR_HOLD_STEER'
    assert result.speed == pytest.approx(.5)


class Scene:
    """Feed fresh, stamped observations unless a test withholds a sensor."""

    def __init__(self, config=Config()):
        self.selector = Selector(config)
        self.time = 10.
        self.position = 0.

    def step(self, *, walls=1, track=False, camera=True, lidar=Command(.4, .1),
             speed=0., distance=0., scan=True, controller_ready=True, reason=None, view=None, manual=None):
        self.time += .05
        self.position += distance
        stamp = round(self.time * 1e9)
        if scan:
            self.selector.on_scan(view or ScanView(True, walls, np.empty(0), np.empty(0)), self.time, stamp)
        self.selector.on_odom(self.position, 0., speed, self.time, stamp)
        if lidar is not None:
            self.selector.on_cmd('lidar', lidar, self.time, stamp)
        if camera:
            self.selector.on_camera(
                reason if reason else (CameraReason.TRACKING if track else CameraReason.NO_LANE),
                LaneState.BOTH if track else LaneState.LOST,
                Command(.30, -.15) if track else None, self.time, stamp,
            )
        return self.selector.tick(self.time, stamp, controller_ready=controller_ready, manual=manual)

    def start_camera(self):
        for _ in range(8):
            result = self.step()
        assert result.state == 'RUN_LIDAR' and result.speed > 0
        for _ in range(17):
            result = self.step(walls=0, track=True)
        assert result.state == 'RUN_CAMERA' and result.speed == pytest.approx(.3)
        return result


def test_manual_override_preserves_path_and_controller_guards(monkeypatch):
    scene = Scene()
    manual = Command(.2, .1)
    assert scene.step(camera=False, lidar=None, manual=manual).state == 'RUN_MANUAL'
    assert scene.step(manual=Command(0., 0.)).speed == 0.
    assert scene.step(controller_ready=False, manual=manual).state == 'WAIT_CONTROLLER_ENABLE'
    monkeypatch.setattr(scene.selector, 'steering_sweep_blockage', lambda *args: 'PATH_BLOCKED')
    result = scene.step(manual=manual)
    assert result.state == 'PATH_BLOCKED' and result.speed == 0.
    scene.selector.estop = True
    assert scene.step(manual=manual).state == 'ESTOP_LATCHED'


def test_camera_dropout_uses_independent_recovery_with_zero_actual_camera_candidate():
    scene = Scene()
    previous = scene.start_camera()
    for _ in range(9):
        result = scene.step(walls=1, lidar=Command(.5, .35), speed=.2, distance=.01)
        assert result.mode == 'camera' and result.state == 'RECOVERY'
        assert 0 < result.speed <= previous.speed
        assert result.steer == pytest.approx(previous.steer)
        assert scene.selector.get_cmd('camera', scene.time, round(scene.time * 1e9)) is None


def test_stamped_mode_handoffs_retain_mode_with_both_or_one_wall():
    scene = Scene()
    scene.start_camera()
    for walls in (2, 1):
        for _ in range(8):
            result = scene.step(walls=walls, track=True)
            assert result.mode == 'camera' and result.speed > 0
    for _ in range(8):
        result = scene.step(walls=2)
    assert result.mode == 'lidar' and result.speed > 0
    for _ in range(8):
        result = scene.step(walls=2, track=True)
        assert result.mode == 'lidar' and result.speed > 0


@pytest.mark.parametrize('failure,expected', [
    ('camera', 'CAMERA_STALE'), ('scan', 'SCAN_STALE'),
    ('command', 'RECOVERY_LIDAR_COMMAND_INVALID'), ('nan', 'RECOVERY_LIDAR_COMMAND_INVALID'),
    ('zero', 'RECOVERY_LIDAR_STOP'),
])
def test_recovery_revoked_when_a_safety_input_fails(failure, expected):
    scene = Scene()
    scene.start_camera()
    assert scene.step(walls=0).state == 'RECOVERY'
    for _ in range(8):
        result = scene.step(
            walls=0, camera=failure != 'camera', scan=failure != 'scan',
            lidar={'command': None, 'nan': Command(float('nan'), 0.),
                   'zero': Command(0., 0.)}.get(failure, Command(.4, 0.)),
        )
    assert result.speed == 0 and result.state == expected
    loss_at = scene.selector.loss_at
    assert scene.step(walls=0).state == 'RECOVERY_STOP'
    assert scene.selector.loss_at == loss_at


def test_distance_budget_slowdown_and_stop_hold_until_source_reconfirmed():
    scene = Scene()
    scene.start_camera()
    speeds = {}
    for index in range(1, 51):
        result = scene.step(walls=0, speed=.15, distance=.02)
        speeds[index] = result.speed
    assert speeds[30] == pytest.approx(.30)
    assert 0 < speeds[31] < speeds[30]
    assert result.distance == pytest.approx(1., abs=.01)
    assert result.state == 'RECOVERY_STOP' and result.speed == 0.
    loss_at = scene.selector.loss_at
    assert scene.step(walls=0, track=True).speed == 0
    assert scene.step(walls=1).speed == 0
    assert scene.selector.loss_at == loss_at
    for _ in range(8):
        result = scene.step(walls=0, track=True, controller_ready=False)
    assert result.speed == 0 and result.state == 'WAIT_CONTROLLER_ENABLE'
    result = scene.step(walls=0, track=True)
    assert result.state == 'RUN_CAMERA' and result.speed > 0


@pytest.mark.parametrize('reason', [CameraReason.INVALID_FRAME, CameraReason.INVALID_PATH,
                                   CameraReason.INVALID_STEERING, CameraReason.SAFETY_STOP])
def test_non_perception_camera_errors_do_not_authorize_recovery(reason):
    scene = Scene()
    scene.start_camera()
    assert scene.step(walls=0, reason=reason).speed == 0
    assert scene.step(walls=0).state != 'RECOVERY'
    if reason == CameraReason.SAFETY_STOP:
        for _ in range(8):
            assert scene.step(walls=0, track=True).state == 'CAMERA_SAFETY_STOP'


@pytest.mark.parametrize('allow_without_camera', [False, True])
def test_lidar_startup_distinguishes_no_camera_from_healthy_no_lane(allow_without_camera):
    scene = Scene(Config(allow_lidar_without_camera=allow_without_camera))
    for _ in range(8):
        result = scene.step(camera=False)
    assert (result.speed > 0) == allow_without_camera
    for _ in range(8):
        result = scene.step()
    assert result.state == 'RUN_LIDAR' and result.speed > 0


def test_camera_debounce_uses_source_spacing_and_sequence():
    evidence = Evidence(.3)
    for index in range(7):
        now = 2. + .05*index
        assert evidence.push(LaneState.BOTH, now, .3, 2_000_000_000 + 1_000_000*index)
    assert not evidence.confirmed()
    assert not evidence.push(LaneState.BOTH, 2.31, .3, 2_006_000_000)
    assert evidence.push(LaneState.BOTH, 2.35, .3, 2_305_000_000) and evidence.confirmed()


def measured_scan(start=-180., stop=179.5, unknown=None, invalid=float('nan'), cfg=Config(), max_range=10.):
    angles = np.arange(start, stop + .001, .5)
    ranges = np.full(angles.size, 4.)
    if unknown:
        ranges[(angles >= unknown[0]) & (angles <= unknown[1])] = invalid
    return scan_view(ranges, math.radians(start), math.radians(.5), .05, max_range, cfg)


def test_direct_sac_accepts_positive_candidate_with_an_observed_front():
    selector = Selector(direct_lidar=True)
    selector.on_scan(measured_scan(unknown=(-21., -10.), invalid=0.), 10.)
    selector.on_odom(0., 0., 0., 10.)
    selector.on_cmd('lidar', Command(.5, 0.), 10.)
    assert path_blockage(selector.scan, 0., .5, selector.c) == 'PATH_UNOBSERVED'
    output = selector.tick(10.05)
    assert output.state == 'RUN_SAC_DIRECT' and output.speed == .5
    assert selector.tick(10.06, controller_ready=False).speed == 0.
    assert selector.tick(10.31).speed == 0.


def test_direct_sac_stops_for_missing_center_obstacles_and_policy_stop():
    selector = Selector(direct_lidar=True)
    selector.scan = measured_scan(unknown=(-3., 3.), invalid=0.)
    result = selector.direct_lidar_motion(Command(.5, 0.), 0., .05, 'RUN_SAC_DIRECT')
    assert result.state == 'RUN_SAC_DIRECT' and result.speed == .5
    selector.scan = measured_scan(unknown=(-9., 9.), invalid=0.)
    assert selector.direct_lidar_motion(Command(.5, 0.), 0., .05, 'RUN_SAC_DIRECT').state == 'SCAN_COVERAGE_LOW'
    angles = np.arange(-180., 180., .5)
    ranges = np.full(angles.size, 4.)
    ranges[angles == 0.] = .25
    selector.scan = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., selector.c)
    result = selector.direct_lidar_motion(Command(.5, 0.), 0., .05, 'RUN_SAC_DIRECT')
    assert result.state == 'COLLISION_GUARD' and result.speed == 0.
    assert selector.direct_lidar_motion(Command(0., 0.), 0., .05, 'RUN_SAC_DIRECT').speed == 0.


def test_direct_sac_slows_for_obstacles_and_checks_measured_speed(monkeypatch):
    selector = Selector(direct_lidar=True)
    selector.scan = measured_scan()
    monkeypatch.setattr(selector, 'steering_sweep_blockage',
                        lambda desired, steer, speed, partial, **kwargs:
                        'COLLISION_GUARD' if speed > .55 else None)
    limited = selector.direct_lidar_motion(Command(1., 0.), 0., .05, 'RUN_SAC_DIRECT')
    assert limited.state == 'RUN_SAC_DIRECT_LIMITED' and limited.speed == .5
    stopped = selector.direct_lidar_motion(Command(1., 0.), .60, .05, 'RUN_SAC_DIRECT')
    assert stopped.state == 'COLLISION_GUARD' and stopped.speed == 0.


def test_direct_sac_ramps_consecutive_speed_requests_but_stops_immediately():
    selector = Selector(direct_lidar=True)
    selector.scan = measured_scan()
    assert selector.direct_lidar_motion(Command(.35, 0.), 0., .05, 'RUN_SAC_DIRECT').speed == .35
    increased = selector.direct_lidar_motion(Command(.9, 0.), .2, .05, 'RUN_SAC_DIRECT')
    assert increased.state == 'RUN_SAC_DIRECT_LIMITED'
    assert increased.speed == pytest.approx(.38)
    assert selector.direct_lidar_motion(Command(.2, 0.), .2, .05, 'RUN_SAC_DIRECT').speed == .2
    assert selector.direct_lidar_motion(None, .2, .05, 'RUN_SAC_DIRECT').speed == 0.


def test_direct_manual_steers_at_neutral_throttle():
    selector = Selector(direct_lidar=True)
    result = selector.direct_lidar_motion(Command(0., -.30), 0., .05, 'RUN_MANUAL')
    assert result.state == 'MANUAL_WAIT' and result.speed == 0.
    assert result.steer == pytest.approx(-math.radians(5.))


def test_manual_recording_uses_joystick_without_lidar_motion_gates():
    selector = Selector(Config(speed_max=1.2), direct_lidar=True, manual_only=True)
    selector.on_cmd('lidar', Command(1., 0.), 10.)
    assert selector.tick(10.05).speed == 0.
    result = selector.tick(10.10, manual=Command(1.3, .1))
    assert result.state == 'RUN_MANUAL' and result.speed == 1.2
    assert selector.tick(10.15, telemetry_ready=False, manual=Command(1.2, 0.)).speed == 0.
    assert selector.tick(10.20, controller_ready=False, manual=Command(1.2, 0.)).speed == 0.
    selector.estop = True
    assert selector.tick(10.25, manual=Command(1.2, 0.)).speed == 0.


@pytest.mark.parametrize('unmeasured', [float('nan'), 0., -float('inf'), 11., float('inf')])
def test_healthy_overall_scan_with_front_plus_minus_nine_unobserved_blocks(unmeasured):
    scan = measured_scan(unknown=(-9., 9.), invalid=unmeasured)
    assert scan.healthy
    assert path_blockage(scan, 0., .5, Config()) == 'PATH_UNOBSERVED'


def test_missing_angles_outside_path_permitted_but_inside_turn_rejected():
    far_side = measured_scan(unknown=(76., 84.))
    assert far_side.healthy
    assert path_blockage(far_side, 0., .5, Config()) is None
    clipped_fov = measured_scan(start=-150., stop=150.)
    assert clipped_fov.healthy and path_blockage(clipped_fov, 0., .5, Config()) is None
    assert path_blockage(clipped_fov, .35, .5, Config()) == 'PATH_UNOBSERVED'
    assert path_blockage(measured_scan(), .35, .5, Config()) is None


def test_partial_side_sector_can_continue_only_an_established_clear_path():
    limited = measured_scan(unknown=(60., 90.), invalid=0.)
    scene = Scene()
    command = Command(.85, 0.)
    assert limited.partial and not limited.healthy
    assert limited.sector_coverage[0] < .65
    for _ in range(10):
        result = scene.step(view=limited, lidar=command)
    assert result.state == 'SCAN_COVERAGE_LOW' and result.speed == 0.
    for _ in range(9):
        result = scene.step(lidar=command)
    assert result.state == 'RUN_LIDAR' and result.speed == .85
    for _ in range(10):
        result = scene.step(view=limited, lidar=command, track=True)
        assert result.state == 'RUN_LIDAR_PARTIAL_SCAN'
        assert result.mode == 'lidar' and result.speed == .5
        assert scene.selector.wall.raw is None
    result = scene.step(view=limited, lidar=Command(.3, 0.))
    assert result.speed == .3
    assert scene.step(view=limited, lidar=command).speed == .3


@pytest.mark.parametrize('missing_front', [True, False])
def test_partial_observation_cannot_reuse_motion_after_stop(missing_front):
    scene = Scene()
    command = Command(.5, 0.)
    for _ in range(9):
        result = scene.step(lidar=command)
    assert result.speed > 0
    missing = measured_scan(unknown=(-26., 26.) if missing_front else (60., 90.), invalid=0.)
    result = scene.step(view=missing, lidar=command if missing_front else Command(0., 0.))
    assert result.state == ('PATH_UNOBSERVED' if missing_front else 'SCAN_COVERAGE_LOW')
    assert result.speed == 0
    for _ in range(8):
        result = scene.step(view=measured_scan(unknown=(60., 90.), invalid=0.), lidar=command)
    assert result.state == 'SCAN_COVERAGE_LOW' and result.speed == 0


def test_partial_view_does_not_discard_a_new_near_return():
    ranges = np.full(720, 4.)
    ranges[480:541] = 0.
    ranges[360] = .15
    scan = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., Config())
    assert scan.partial
    assert path_blockage(scan, 0., .3, Config(), allow_partial=True) == 'COLLISION_GUARD'


def test_lidar_can_hold_an_observed_steering_angle_without_accelerating():
    selector = Selector()
    selector.started = True
    selector.normal_motion_mode = 'lidar'
    selector.last_speed = .62
    selector.scan = measured_scan(start=-150., stop=150.)
    result = selector.guarded_motion('RUN_LIDAR', .85, .35, .2, .05, 10.)
    assert (result.state, result.steer, result.speed) == ('RUN_LIDAR_HOLD_STEER', 0., .5)
    selector.scan = measured_scan(unknown=(-7., 7.), invalid=0.)
    result = selector.guarded_motion('RUN_LIDAR', .85, .35, .2, .05, 10.05)
    assert result.state == 'PATH_UNOBSERVED' and result.speed == 0.


def test_unobserved_curve_can_start_straight_at_checked_floor():
    selector = Selector(Config(lidar_min_running_speed=1.))
    selector.scan = measured_scan(start=-150., stop=150.)
    result = selector.guarded_motion('RUN_LIDAR', .8, .35, 0., .05, 10.)
    assert (result.state, result.speed, result.steer) == ('RUN_LIDAR_HOLD_STEER', 1., 0.)


def test_running_floor_can_continue_through_missing_side_sector_but_not_missing_front():
    scene = Scene(Config(lidar_min_running_speed=1.))
    for _ in range(9):
        result = scene.step(lidar=Command(.85, 0.))
    assert result.speed == 1.
    side = measured_scan(unknown=(60., 90.), invalid=0.)
    assert scene.step(view=side, speed=.9).speed == 1.
    front = measured_scan(unknown=(-26., 26.), invalid=0.)
    assert scene.step(view=front, speed=.9).speed == 0.
    assert scene.step(view=side).speed == 0.


def test_positive_infinity_remains_explicit_policy_and_all_no_return_is_invalid():
    config = Config(allow_positive_inf=True)
    assert path_blockage(measured_scan(unknown=(-9., 9.), invalid=float('inf'), cfg=config),
                         0., .5, config) is None
    assert not measured_scan(unknown=(-180., 179.5), invalid=float('inf'), cfg=config).healthy


@pytest.mark.parametrize('range_m,expected', [(.19, 'COLLISION_GUARD'), (.20, None)])
def test_measured_lidar_to_nose_distance_with_guard_margin(range_m, expected):
    config = Config()
    ranges = np.full(720, 4.)
    ranges[360] = range_m
    scan = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., config)
    assert scan.healthy
    assert path_blockage(scan, 0., 0., config, stationary=True) == expected


@pytest.mark.parametrize('gap_width,expected', [(.46, 'COLLISION_GUARD'), (.48, None)])
def test_measured_body_width_keeps_existing_lateral_margin(gap_width, expected):
    half_gap = gap_width / 2
    scan = ScanView(True, 0, np.array([.30, .30]), np.array([-half_gap, half_gap]))
    assert path_blockage(scan, 0., 0., Config(), stationary=True) == expected


def test_swept_polygon_beyond_first_return_is_unobserved_even_with_full_angular_coverage():
    angles = np.radians(np.arange(-180., 180., .5))
    ranges = np.full(angles.size, 4.)
    measured = np.ones(angles.size, dtype=bool)
    polygon = [(1., .2), (1., -.2), (.6, -.2), (.6, .2)]
    clear = BeamCoverage(angles, ranges.copy(), measured, math.radians(.5), .05, 10.)
    assert clear.covers(polygon, .275, .3)
    ranges[np.argmin(np.abs(angles))] = .25
    occluded = BeamCoverage(angles, ranges, measured, math.radians(.5), .05, 10.)
    assert not occluded.covers(polygon, .275, .3)


def test_lagging_controller_angle_can_block_a_clear_target_and_settle_at_rest():
    selector = Selector()
    selector.scan = ScanView(True, 1, np.array([1.0]), np.array([0.0]))
    selector.last_steer = .35
    selector.estimated_steer = 0.
    assert path_blockage(selector.scan, .35, .8, selector.c) is None
    assert path_blockage(selector.scan, 0., .8, selector.c) == 'COLLISION_GUARD'
    blocked = selector.guarded_motion('RUN_LIDAR', .8, .35, .2, .05, 10.)
    assert blocked.state == 'COLLISION_GUARD' and blocked.speed == 0
    selector.estimated_steer = .35
    cleared = selector.guarded_motion('RUN_LIDAR', .8, .35, 0., .05, 10.4)
    assert cleared.state == 'RUN_LIDAR' and cleared.speed > 0


def test_lidar_only_restarts_with_partial_side_scan_and_observed_path():
    scene = Scene(Config(allow_lidar_without_camera=True))
    for angles, moving in [((60., 90.), True), ((-26., 26.), False), ((60., 90.), True)]:
        for _ in range(12):
            result = scene.step(camera=False, view=measured_scan(unknown=angles, invalid=0.),
                                lidar=Command(.85, 0.))
        assert (result.speed > 0.) == moving


def test_zero_as_clear_preview_keeps_open_lidar_context_and_stops_for_obstacles():
    config = Config(allow_lidar_without_camera=True)
    angles = np.arange(-180., 180., .5)
    ranges = np.where(np.abs(angles) < 22., 0., 4.)
    scene = Scene(config)
    scene.selector = Selector(config, zero_as_clear=True)
    view = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., config,
                     zero_as_clear=True)
    assert view.healthy and view.walls == 0
    for _ in range(12):
        result = scene.step(camera=False, view=view, lidar=Command(.4, 0.))
    assert result.state == 'RUN_LIDAR' and result.speed > 0.

    ranges[len(ranges) // 2] = .15
    obstacle = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., config,
                         zero_as_clear=True)
    result = scene.step(camera=False, view=obstacle, lidar=Command(.4, 0.))
    assert result.state == 'COLLISION_GUARD' and result.speed == 0.


def test_camera_track_zero_as_clear_starts_but_stops_for_missing_scan_or_obstacle():
    config = Config(camera_track=True)
    angles = np.arange(-180., 180., .5)
    ranges = np.where(np.abs(angles) < 22., 0., 4.)
    scene = Scene(config)
    scene.selector = Selector(config, zero_as_clear=True)
    view = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., config, zero_as_clear=True)

    for _ in range(12):
        result = scene.step(track=True, lidar=None, view=view)
    assert result.state == 'RUN_CAMERA' and result.speed > 0.

    ranges[len(ranges) // 2] = .15
    obstacle = scan_view(ranges, -math.pi, math.radians(.5), .05, 10., config, zero_as_clear=True)
    result = scene.step(track=True, lidar=None, view=obstacle)
    assert result.state == 'COLLISION_GUARD' and result.speed == 0.

    empty = scan_view(np.zeros_like(ranges), -math.pi, math.radians(.5), .05, 10., config, zero_as_clear=True)
    assert not empty.healthy and not empty.partial
    assert scene.step(track=True, lidar=None, view=empty).speed == 0.


def test_integrated_track_lidar_matches_standalone_without_a_lane():
    standalone = Scene()
    standalone.selector = Selector(Config(allow_lidar_without_camera=True), zero_as_clear=True)
    integrated = Scene()
    integrated.selector = Selector(
        Config(camera_track=True, allow_lidar_without_camera=True), zero_as_clear=True,
    )

    for _ in range(10):
        expected = standalone.step(walls=0, camera=False)
        assert integrated.step(walls=0) == expected
    assert expected.state == 'RUN_LIDAR'

    nearby = ScanView(True, 0, np.array([.20]), np.array([-.10]))
    for speed in (0., 0., .4, .4):
        command = Command(speed, 0.)
        expected = standalone.step(camera=False, lidar=command, view=nearby)
        assert integrated.step(lidar=command, view=nearby) == expected


def test_integrated_track_stale_camera_hands_over_only_in_confirmed_corridor():
    scene = Scene()
    scene.selector = Selector(
        Config(camera_track=True, allow_lidar_without_camera=True), zero_as_clear=True,
    )
    for _ in range(10):
        result = scene.step(walls=0, track=True)
    assert result.state == 'RUN_CAMERA'

    result = scene.step(walls=0, reason=CameraReason.STALE)
    assert (result.mode, result.state, result.speed) == ('camera', 'CAMERA_STALE', 0.)
    for _ in range(20):
        result = scene.step(walls=2, reason=CameraReason.STALE)
    assert (result.mode, result.state, result.speed) == ('lidar', 'RUN_LIDAR', .4)
