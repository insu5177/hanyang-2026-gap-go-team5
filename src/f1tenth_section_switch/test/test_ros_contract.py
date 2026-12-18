import json
import math
from pathlib import Path
import runpy
import time

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('vesc_msgs.msg')
pytest.importorskip('cv_bridge')

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, Float64, String
from vesc_msgs.msg import VescStateStamped

from f1tenth_current_control.current_node import CurrentNode
from f1tenth_section_switch.camera_core import CameraFrame, CameraResult
from f1tenth_section_switch.camera_node import CameraCommandNode
from f1tenth_section_switch.core import CameraReason, Command, LaneState
from f1tenth_section_switch.node import SectionSwitch
from f1tenth_section_switch.ros_topics import (
    BEV_IMAGE, CAMERA_COMMAND, CONDITIONED_SCAN, DRIVE, ESTOP, GUARDED_ESTOP, GUARDED_REFERENCE, HARDWARE_TOPICS,
    PREVIEW, YELLOW_BEV_IMAGE,
)
from f1tenth_section_switch.stamped_lane_node import StampedLaneDetector
from f1tenth_section_switch.yellow_filter import YellowLaneFilter, keep_yellow


@pytest.fixture
def context(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    ros_context = Context()
    rclpy.init(
        args=[], context=ros_context, domain_id=187, signal_handler_options=SignalHandlerOptions.NO,
    )
    yield ros_context
    ros_context.try_shutdown()


def test_resolved_preview_and_explicit_drive_permission(context):
    node = SectionSwitch(context=context)
    try:
        assert node.pub.topic_name == PREVIEW
        assert node.guarded_reference is None and node.guarded_estop is None
        assert all(node.count_publishers(topic) == 0 for topic in HARDWARE_TOPICS | {ESTOP, DRIVE})
    finally:
        node.destroy_node()
    with pytest.raises(ValueError, match='Explicit allow_drive'):
        SectionSwitch(context=context, parameter_overrides=[Parameter('output_topic', value=DRIVE)])


def test_distributed_yaml_is_accepted_by_both_nodes(context):
    config = Path(__file__).resolve().parents[1] / 'config' / 'switch.yaml'
    arguments = ['--ros-args', '--params-file', str(config)]
    switch = SectionSwitch(context=context, cli_args=arguments)
    camera = CameraCommandNode(context=context, cli_args=arguments)
    try:
        assert not switch.cfg.allow_estimated_entry
        assert switch.cfg.recovery_slow_distance == .6
        assert (
            switch.cfg.car_front, switch.cfg.car_rear, switch.cfg.car_half_width, switch.cfg.lidar_offset,
        ) == pytest.approx((.36, .24, .20, .20))
        assert all(switch.describe_parameter(name).read_only for name in (
            'car_front', 'car_rear', 'car_half_width', 'lidar_offset',
        ))
        assert camera.adapter.config.speed == .30
    finally:
        camera.destroy_node()
        switch.destroy_node()


def full_scan():
    scan = LaserScan()
    scan.header.frame_id = 'laser_frame'
    scan.angle_min = -math.pi
    scan.angle_increment = math.radians(.5)
    scan.angle_max = scan.angle_min + 719*scan.angle_increment
    scan.range_min, scan.range_max = .01, 10.
    scan.ranges = [4.] * 720
    return scan


def test_linked_gap_requires_a_conditioned_scan_stamp(context, monkeypatch):
    switch = SectionSwitch(context=context, parameter_overrides=[
        Parameter('publish_conditioned_scan', value=True),
    ])
    forwarded = []
    monkeypatch.setattr(switch.conditioned_scan, 'publish', forwarded.append)
    try:
        assert switch.conditioned_scan.topic_name == CONDITIONED_SCAN
        scan = full_scan()
        scan.header.stamp = switch.get_clock().now().to_msg()
        switch.scan_cb(scan)
        switch.scan_cb(scan)
        assert len(forwarded) == 1 and forwarded[0] is not scan
        assert forwarded[0].header == scan.header and forwarded[0].ranges == scan.ranges

        command = AckermannDriveStamped()
        command.header.frame_id = 'base_link'
        command.header.stamp = scan.header.stamp
        command.drive.speed = .4
        switch.cmd_cb('lidar', command)
        assert switch.selector.cmd['lidar'][1].speed == .4

        command.header.stamp = switch.get_clock().now().to_msg()
        switch.cmd_cb('lidar', command)
        assert switch.selector.cmd['lidar'][1] is None
        assert all(switch.count_publishers(topic) == 0 for topic in HARDWARE_TOPICS | {DRIVE})
    finally:
        switch.destroy_node()


def test_lidar_only_profile_requires_preview_output(context):
    with pytest.raises(ValueError, match='LiDAR-only profile requires the preview output'):
        SectionSwitch(context=context, parameter_overrides=[
            Parameter('output_topic', value=DRIVE), Parameter('allow_drive', value=True),
            Parameter('lidar_only_preview', value=True),
        ])


def test_lidar_only_enables_guarded_output_without_camera_subscription(context):
    node = SectionSwitch(context=context, parameter_overrides=[
        Parameter('output_topic', value=DRIVE), Parameter('allow_drive', value=True),
        Parameter('hardware_output', value=True), Parameter('lidar_only', value=True),
    ])
    try:
        assert node.cfg.allow_lidar_without_camera
        assert node.camera_topic not in {subscription.topic_name for subscription in node.subscriptions}
        assert node.guarded_reference.topic_name == GUARDED_REFERENCE
        assert node.guarded_estop.topic_name == GUARDED_ESTOP
    finally:
        node.destroy_node()


def test_manual_only_blocks_sac_and_requires_both_buttons(context):
    node = SectionSwitch(context=context, parameter_overrides=[
        Parameter('lidar_only', value=True), Parameter('lidar_policy', value='sac_direct'),
        Parameter('manual_button', value=5), Parameter('manual_only', value=True),
    ])
    try:
        joy = Joy(axes=[0.] * 7, buttons=[0] * 6)
        node.joy_cb(joy)
        joy.buttons[4] = 1
        node.joy_cb(joy)
        assert node.joystick_override(time.monotonic()).speed == 0.
        joy.buttons[5] = 1
        node.joy_cb(joy)
        joy.axes = [0., 0., 0., .5, 0., 0., 0.]
        node.joy_cb(joy)
        command = node.joystick_override(time.monotonic())
        assert command.speed == 0. and command.steer == .15
        joy.axes = [0., 0., 0., .5, .28, 0., 1.]
        node.joy_cb(joy)
        command = node.joystick_override(time.monotonic())
        assert command.speed == pytest.approx(.68) and command.steer == .30
        joy.axes[4] = 1.
        node.joy_cb(joy)
        command = node.joystick_override(time.monotonic())
        assert command.speed == 1. and command.steer == .30
        joy.buttons[5] = 0
        node.joy_cb(joy)
        assert node.joystick_override(time.monotonic()).speed == 0.
    finally:
        node.destroy_node()


@pytest.fixture
def guarded_gap(context):
    path = Path(get_package_prefix('gap_follow')) / 'lib/gap_follow/reactive_node.py'
    planner_type = runpy.run_path(str(path))['ReactiveFollowGap']
    config = Path(__file__).resolve().parents[1] / 'config' / 'switch.yaml'
    planner = planner_type(context=context, cli_args=['--ros-args', '--params-file', str(config)],
                           parameter_overrides=[Parameter('guarded_scan', value=True)])
    try:
        yield planner
    finally:
        planner.destroy_node()


@pytest.mark.parametrize('unknown', [0., float('inf'), float('nan'), 10.1])
def test_guarded_gap_does_not_promote_unknown_beams_to_free_space(guarded_gap, unknown):
    scan = full_scan()
    scan.ranges = [unknown] * 720
    plan = guarded_gap.guarded_plan(scan, .05)
    assert plan.speed == 0. and plan.reason == 'NO_MEASURED_GAP'
    assert plan.front_measured == 0


def test_gap_retains_new_close_returns_and_the_source_stamp(guarded_gap, monkeypatch):
    planner = guarded_gap
    commands = []
    monkeypatch.setattr(planner.drive_publisher, 'publish', commands.append)
    scan = full_scan()
    scan.header.stamp = planner.get_clock().now().to_msg()
    planner.guarded_callback(scan)
    planner.guarded_callback(scan)
    assert len(commands) == 1 and commands[-1].drive.speed > 0
    assert commands[-1].header.stamp == scan.header.stamp

    scan.header.stamp = planner.get_clock().now().to_msg()
    scan.ranges[360] = .14
    planner.guarded_callback(scan)
    assert len(commands) == 2
    assert commands[-1].drive.speed == 0.
    assert commands[-1].header.stamp == scan.header.stamp


def test_gap_scores_the_reachable_endpoint_using_its_own_clearance(guarded_gap, monkeypatch):
    def arcs(x, y, gap, *, candidates):
        assert candidates[-1] == pytest.approx(math.radians(2.8))
        assert all(abs(theta) <= math.radians(2.8) for theta in candidates)
        distances = np.full(candidates.size, 2.)
        distances[-1] = .1
        return candidates[-1], distances

    monkeypatch.setattr(guarded_gap, 'evaluate_arcs', arcs)
    plan = guarded_gap.guarded_plan(full_scan(), .028)
    assert plan.steer == pytest.approx(math.radians(2.8))
    assert plan.clearance == .1 and plan.speed == 0.


@pytest.mark.parametrize(
    'node_type, topic', [(SectionSwitch, PREVIEW), (CameraCommandNode, CAMERA_COMMAND)],
)
def test_remapping_any_candidate_output_to_drive_is_rejected(context, node_type, topic):
    with pytest.raises(ValueError, match='must not be remapped'):
        node_type(context=context, cli_args=['--ros-args', '-r', f'{topic}:={DRIVE}'])


def test_duplicate_drive_publisher_latches_and_stops_switch_publishing(context, monkeypatch):
    switch = SectionSwitch(context=context, parameter_overrides=[
        Parameter('output_topic', value=DRIVE), Parameter('allow_drive', value=True),
    ])
    other = Node('other_drive_publisher', context=context)
    other.create_publisher(AckermannDriveStamped, DRIVE, 1)
    try:
        deadline = time.monotonic() + 2.
        while switch.count_publishers(DRIVE) != 2 and time.monotonic() < deadline:
            time.sleep(.02)
        assert switch.count_publishers(DRIVE) == 2
        commands = []
        monkeypatch.setattr(switch, 'publish', lambda *args: commands.append(args))
        switch.tick()
        assert switch.drive_conflict
        assert switch.selector.last_state == 'DRIVE_PUBLISHER_CONFLICT'
        assert commands == []
    finally:
        other.destroy_node()
        switch.destroy_node()


def test_vesc_and_estop_callbacks_latch_faults(context):
    switch = SectionSwitch(context=context)
    try:
        switch.estop_cb(Bool(data=True))
        switch.estop_cb(Bool(data=False))
        assert switch.selector.estop

        fault = VescStateStamped()
        fault.header.stamp = switch.get_clock().now().to_msg()
        fault.state.fault_code = 7
        switch.telemetry_cb(fault)
        healthy = VescStateStamped()
        healthy.header.stamp = switch.get_clock().now().to_msg()
        switch.telemetry_cb(healthy)
        assert switch.selector.hardware_fault == 'vesc_fault_7'
    finally:
        switch.destroy_node()


def test_current_controller_hard_fault_status_latches(context):
    switch = SectionSwitch(context=context)
    try:
        status = String(data=json.dumps({
            'state': 'motor_overcurrent', 'stamp': switch.get_clock().now().nanoseconds / 1e9,
        }))
        switch.controller_status_cb(status)
        assert switch.selector.hardware_fault == 'motor_overcurrent'
    finally:
        switch.destroy_node()


def test_idle_telemetry_gap_waits_and_recovers_but_armed_gap_latches(context, monkeypatch):
    switch = SectionSwitch(context=context, parameter_overrides=[
        Parameter('output_topic', value=DRIVE), Parameter('allow_drive', value=True),
        Parameter('hardware_output', value=True), Parameter('manual_button', value=5),
    ])
    monkeypatch.setattr(switch, 'drive_graph_ready', lambda now: True)
    try:
        sample = VescStateStamped()
        sample.header.stamp = switch.get_clock().now().to_msg()
        switch.telemetry_cb(sample)
        fresh = switch.telemetry
        assert fresh is not None
        switch.telemetry = type(fresh)(fresh.received - 1., fresh.stamp_ns)
        switch.manual_mode = 'auto'
        switch.tick()
        assert switch.selector.last_state == 'WAIT_TELEMETRY'
        assert switch.selector.hardware_fault is None
        assert switch.manual_mode == 'wait'

        sample.header.stamp = switch.get_clock().now().to_msg()
        switch.telemetry_cb(sample)
        switch.tick()
        assert switch.selector.last_state == 'WAIT_CONTROLLER_ENABLE'
        assert switch.selector.hardware_fault is None

        switch.controller_was_active = True
        switch.telemetry = type(fresh)(fresh.received - 1., fresh.stamp_ns)
        switch.tick()
        assert switch.selector.hardware_fault == 'vesc_telemetry_timeout'
        assert switch.selector.last_state == 'HARDWARE_FAULT_LATCHED'
    finally:
        switch.destroy_node()


def test_controller_telemetry_timeout_latches_only_after_activation(context):
    switch = SectionSwitch(context=context, parameter_overrides=[Parameter('require_controller', value=True)])
    try:
        def publish_state(state, active=False):
            switch.controller_status_cb(String(data=json.dumps({
                'state': state, 'active': active, 'output_enabled': False, 'steering': 0.,
                'stamp': switch.get_clock().now().nanoseconds / 1e9,
            })))

        publish_state('telemetry_invalid_or_timeout')
        assert switch.selector.hardware_fault is None
        publish_state('active', True)
        publish_state('telemetry_stamp_expired')
        assert switch.selector.hardware_fault == 'telemetry_stamp_expired'
    finally:
        switch.destroy_node()


def test_camera_node_stops_immediately_and_does_not_restamp_motion(context, monkeypatch):
    camera = CameraCommandNode(context=context)
    commands = []

    def record(result):
        commands.append(result)
        return True

    monkeypatch.setattr(camera, 'publish', record)
    try:
        stamp = camera.get_clock().now().nanoseconds
        tracking = CameraFrame(stamp, 'image', LaneState.BOTH, 'VALID_PATH', .5)
        camera.on_frame(String(data=tracking.encode()))
        camera.on_frame(String(data=tracking.encode()))
        camera.tick()
        assert len(commands) == 1
        assert commands[0].command.speed > 0 and commands[0].command.steer < 0
        lost = CameraFrame(stamp + 1, 'image', LaneState.LOST, 'INVALID_PATH')
        camera.on_frame(String(data=lost.encode()))
        assert len(commands) == 2 and commands[1].command.speed == 0
        assert commands[1].reason == CameraReason.NO_LANE
    finally:
        camera.destroy_node()


@pytest.mark.parametrize('stop_speed', [0., float('nan')])
def test_stop_or_invalid_command_with_repeated_stamp_revokes_motion(context, stop_speed):
    switch = SectionSwitch(context=context)
    try:
        command = AckermannDriveStamped()
        command.header.frame_id = 'base_link'
        command.header.stamp = switch.get_clock().now().to_msg()
        command.drive.speed = .5
        switch.cmd_cb('lidar', command)
        latest = switch.selector.get_cmd('lidar', time.monotonic(), switch.get_clock().now().nanoseconds)
        assert latest.speed == .5
        command.drive.speed = stop_speed
        switch.cmd_cb('lidar', command)
        latest = switch.selector.get_cmd('lidar', time.monotonic(), switch.get_clock().now().nanoseconds)
        if stop_speed == 0.:
            assert latest.speed == 0.
        else:
            assert latest is None
    finally:
        switch.destroy_node()


def test_yellow_filter_preserves_only_yellow_pixels():
    frame = np.asarray([[[0, 255, 255], [255, 255, 255], [255, 0, 0]]], dtype=np.uint8)
    result = keep_yellow(frame)
    assert result[0, 0].tolist() == [0, 255, 255]
    assert not np.any(result[0, 1:])


def test_yellow_filter_preserves_image_header(context, monkeypatch):
    node = YellowLaneFilter(context=context)
    messages = []
    try:
        assert node.pub.topic_name == YELLOW_BEV_IMAGE
        monkeypatch.setattr(node.pub, 'publish', messages.append)
        image = node.bridge.cv2_to_imgmsg(np.zeros((1, 1, 3), dtype=np.uint8), encoding='bgr8')
        image.header.frame_id = 'camera'
        image.header.stamp.sec = 42
        node.on_image(image)
        assert len(messages) == 1
        assert messages[0].header == image.header
    finally:
        node.destroy_node()


@pytest.mark.parametrize('colors,expected', [
    ([(255, 255, 255)], [[0, 0, 0]]),
    ([(0, 255, 255)], [[0, 255, 255]]),
    ([(0, 255, 255), (255, 255, 255)], [[0, 255, 255], [0, 0, 0]]),
])
def test_yellow_filter_white_yellow_and_mixed_images(colors, expected):
    assert keep_yellow(np.asarray([colors], dtype=np.uint8))[0].tolist() == expected


@pytest.mark.parametrize('paint,extra_white,expected', [
    ((255, 255, 255), False, LaneState.LOST),
    ((0, 255, 255), False, LaneState.BOTH),
    ((0, 255, 255), True, LaneState.BOTH),
])
def test_filter_and_team_detector_create_one_result_for_the_same_image(context, monkeypatch,
                                                               paint, extra_white, expected):
    base_init = Node.__init__

    def use_course_params(node, name, *args, **kwargs):
        if name == 'lane_detection':
            kwargs.update(
                context=context, cli_args=['--ros-args', '-r', f'{BEV_IMAGE}:={YELLOW_BEV_IMAGE}'],
                parameter_overrides=[Parameter('expected_bev_topic', value=YELLOW_BEV_IMAGE),
                                     Parameter('show_debug', value=False)],
            )
        base_init(node, name, *args, **kwargs)

    monkeypatch.setattr(Node, '__init__', use_course_params)
    filter_node = YellowLaneFilter(context=context)
    detector = StampedLaneDetector()
    frames = []
    monkeypatch.setattr(filter_node.pub, 'publish', detector.callback)
    monkeypatch.setattr(detector.frame_pub, 'publish', frames.append)
    try:
        image = np.zeros((600, 960, 3), dtype=np.uint8)
        image[:, 270:279] = image[:, 680:689] = paint
        if extra_white:
            image[:, 450:460] = (255, 255, 255)
        message = filter_node.bridge.cv2_to_imgmsg(image, encoding='bgr8')
        stamp = filter_node.get_clock().now()
        message.header.stamp = stamp.to_msg()
        message.header.frame_id = 'original_bev'
        filter_node.on_image(message)
        filter_node.on_image(message)
        assert len(frames) == 1
        frame = CameraFrame.decode(frames[0].data)
        assert frame.stamp_ns == stamp.nanoseconds and frame.frame_id == 'original_bev'
        assert frame.lane == expected
        assert (frame.normalized is not None) == (expected == LaneState.BOTH)
    finally:
        detector.destroy_node()
        filter_node.destroy_node()


def test_atomic_camera_observation_rejects_reissued_source_stamp(context):
    switch = SectionSwitch(context=context)
    try:
        stamp = switch.get_clock().now().nanoseconds
        good = CameraResult(CameraReason.TRACKING, Command(.30, -.1), LaneState.BOTH, stamp, 'bev')
        switch.camera_cb(String(data=good.encode(stamp)))
        recorded = switch.selector.lane.last
        incompatible = CameraResult(CameraReason.NO_LANE, lane=LaneState.LOST, stamp_ns=stamp, frame_id='bev')
        switch.camera_cb(String(data=incompatible.encode(stamp + 10)))
        assert switch.selector.lane.last == recorded
        assert switch.selector.camera_reason == CameraReason.TRACKING
    finally:
        switch.destroy_node()


def test_legacy_adapter_never_accepts_camera_motion(context):
    camera = CameraCommandNode(context=context, parameter_overrides=[Parameter('input_mode', value='legacy')])
    try:
        camera.tick()
        assert camera.last_result.reason == CameraReason.LEGACY
        assert camera.last_result.command.speed == 0.
    finally:
        camera.destroy_node()


def test_controller_deactivation_is_latched_even_after_fresh_active_status(context):
    switch = SectionSwitch(context=context, parameter_overrides=[Parameter('require_controller', value=True)])
    try:
        for active, state in [(True, 'active'), (False, 'enable_timeout'), (True, 'active')]:
            switch.controller_status_cb(String(data=json.dumps({
                'active': active, 'state': state, 'output_enabled': False, 'steering': 0.,
                'stamp': switch.get_clock().now().nanoseconds / 1e9,
            })))
        assert switch.selector.hardware_fault == 'controller_deactivated:enable_timeout'
        switch.tick()
        assert switch.selector.last_state == 'HARDWARE_FAULT_LATCHED'
    finally:
        switch.destroy_node()


def test_interlock_blocks_real_team_controller_with_duplicate_public_drive(context, monkeypatch):
    base_init = Node.__init__

    def init_with_test_topics(node, name, *args, **kwargs):
        if name == 'current_controller':
            kwargs.update(context=context, parameter_overrides=[
                Parameter('reference_topic', value=GUARDED_REFERENCE),
                Parameter('estop_topic', value=GUARDED_ESTOP),
                Parameter('output_enabled', value=False),
            ])
        base_init(node, name, *args, **kwargs)

    monkeypatch.setattr(Node, '__init__', init_with_test_topics)
    controller = CurrentNode()
    switch = SectionSwitch(context=context, parameter_overrides=[
        Parameter('output_topic', value=DRIVE), Parameter('allow_drive', value=True),
    ])
    fixture = Node('interlock_fixture', context=context)
    for node in (switch, controller):
        for timer in node.timers:
            timer.cancel()
    executor = SingleThreadedExecutor(context=context)
    for node in (switch, controller, fixture):
        executor.add_node(node)
    brake = []
    fixture.create_subscription(Float64, '/control/preview/commands/motor/brake', brake.append, 10)
    odom_pub = fixture.create_publisher(Odometry, '/vesc/odom', 10)
    telemetry_pub = fixture.create_publisher(VescStateStamped, '/sensors/core', 10)
    enable = fixture.create_publisher(Bool, '/control/enable', 10)
    public_estop = fixture.create_publisher(Bool, ESTOP, 10)

    def wait_for(condition):
        limit = time.monotonic() + 1.
        while not condition() and time.monotonic() < limit:
            executor.spin_once(timeout_sec=.01)
        assert condition()

    def control_tick():
        controller.previous_tick = time.monotonic() - .02
        controller.tick()

    try:
        wait_for(lambda: switch.guarded_controller_link() and enable.get_subscription_count() == 1
                 and odom_pub.get_subscription_count() == 2 and telemetry_pub.get_subscription_count() == 2)
        odom = Odometry()
        odom.header.stamp = fixture.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = .15
        odom_pub.publish(odom)
        telemetry = VescStateStamped()
        telemetry.header.stamp = fixture.get_clock().now().to_msg()
        telemetry.state.voltage_input = 11.2
        telemetry.state.ntc_temp_mos1 = 30.
        telemetry_pub.publish(telemetry)
        switch.guarded_reference.publish(switch.command_message(.4, 0.))
        enable.publish(Bool(data=True))
        wait_for(lambda: controller.odom is not None and controller.telemetry is not None
                 and controller.reference is not None and controller.gate.level)
        control_tick()
        assert controller.was_active and controller.gate.armed

        competitor = fixture.create_publisher(AckermannDriveStamped, DRIVE, 10)
        wait_for(lambda: switch.count_publishers(DRIVE) == 2)
        competitor.publish(switch.command_message(.9, .2))
        switch.tick()
        assert switch.drive_conflict
        wait_for(lambda: controller.estop and controller.reference[1].drive.speed == 0.)
        control_tick()
        assert not controller.gate.armed and controller.gate.reason == 'estop'
        wait_for(lambda: any(msg.data > 0 for msg in brake))

        competitor.publish(switch.command_message(.9, 0.))
        public_estop.publish(Bool(data=False))
        enable.publish(Bool(data=False))
        wait_for(lambda: not controller.gate.level)
        enable.publish(Bool(data=True))
        wait_for(lambda: controller.gate.level)
        control_tick()
        assert controller.estop and not controller.gate.armed
        fixture.destroy_publisher(competitor)
        wait_for(lambda: switch.count_publishers(DRIVE) == 1)
        switch.tick()
        assert switch.drive_conflict and switch.selector.last_state == 'DRIVE_PUBLISHER_CONFLICT'
        assert not controller.p['output_enabled']
        assert all(fixture.count_publishers(topic) == 0 for topic in HARDWARE_TOPICS)
    finally:
        executor.shutdown()
        for node in (switch, controller, fixture):
            node.destroy_node()
