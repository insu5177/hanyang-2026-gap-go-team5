"""Test adapter methods with message doubles; this is not a ROS executor test."""
import importlib
import json
import math
import sys
import unittest
from types import ModuleType, SimpleNamespace
from unittest.mock import patch

from f1tenth_current_control.control import EnableGate


def load_adapter():
    modules = {}
    for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'ackermann_msgs', 'ackermann_msgs.msg',
                 'nav_msgs', 'nav_msgs.msg', 'std_msgs', 'std_msgs.msg', 'vesc_msgs', 'vesc_msgs.msg'):
        modules[name] = ModuleType(name)
    modules['rclpy.node'].Node = object
    for name in ('QoSProfile', 'ReliabilityPolicy', 'HistoryPolicy'):
        setattr(modules['rclpy.qos'], name, object)
    for mod, names in [('ackermann_msgs.msg', ['AckermannDriveStamped']),
                       ('nav_msgs.msg', ['Odometry']), ('std_msgs.msg', ['Bool', 'Float64', 'String']),
                       ('vesc_msgs.msg', ['VescStateStamped'])]:
        for name in names:
            setattr(modules[mod], name, SimpleNamespace)
    with patch.dict(sys.modules, modules):
        name = 'f1tenth_current_control.current_node'
        previous = sys.modules.pop(name, None)
        result = importlib.import_module(name).CurrentNode
        sys.modules.pop(name, None)
        if previous is not None:
            sys.modules[name] = previous
    return result


CurrentNode = load_adapter()


class AdapterTests(unittest.TestCase):
    def node(self):
        n = CurrentNode.__new__(CurrentNode)
        n.p = dict(temperature_field='auto', future_tolerance=0.05,
                   reference_timeout=0.25, odom_timeout=0.2, telemetry_timeout=0.3,
                   odom_child_frame='base_link', motor_direction=-1.0)
        n.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_000_000_000))
        return n

    def message(self, stamp=10, child='base_link'):
        return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=stamp, nanosec=0)),
                               child_frame_id=child, drive=SimpleNamespace(speed=0.2, steering_angle=0.1),
                               twist=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.2))))

    def test_stamp_zero_old_and_future(self):
        n = self.node()
        for stamp in (0, 9, 11):
            self.assertFalse(n.stamp_valid(self.message(stamp), 0.2))
        self.assertTrue(n.stamp_valid(self.message(10), 0.2))

    def test_reference_invalid_replaces_last_valid(self):
        n = self.node()
        msg = self.message()
        n.reference_cb(msg)
        self.assertIsNotNone(n.reference)
        msg.drive.speed = math.nan
        n.reference_cb(msg)
        self.assertIsNone(n.reference)

    def test_negative_reference_rejected(self):
        n = self.node()
        msg = self.message()
        msg.drive.speed = -0.1
        n.reference_cb(msg)
        self.assertIsNone(n.reference)

    def test_odom_child_contract(self):
        n = self.node()
        n.odom_cb(self.message(child='wrong_frame'))
        self.assertIsNone(n.odom)
        n.odom_cb(self.message())
        self.assertIsNotNone(n.odom)

    def test_temperature_schema_and_unpopulated_fields(self):
        n = self.node()
        self.assertEqual(n.temperature(SimpleNamespace(temperature_pcb=32.0)), 32)
        self.assertEqual(n.temperature(SimpleNamespace(temp_fet=0.0, ntc_temp_mos1=36.0)), 36)
        self.assertTrue(math.isnan(n.temperature(SimpleNamespace(temp_fet=0.0))))

    def test_only_one_motor_command_per_tick(self):
        n = self.node()
        sent = []
        n.current_pub = SimpleNamespace(publish=lambda m: sent.append(('current', m.data)))
        n.brake_pub = SimpleNamespace(publish=lambda m: sent.append(('brake', m.data)))
        n.publish_motor(0, 1)
        self.assertEqual(sent, [('brake', 1)])
        sent.clear()
        n.publish_motor(2, 0)
        self.assertEqual(sent, [('current', -2)])
        sent.clear()
        n.publish_motor(0, 0)
        self.assertEqual(sent, [('current', 0)])

    def test_diagnostics_report_input_error_while_lb_is_released(self):
        n = self.node()
        n.p.update(output_enabled=False, max_loop_dt=0.1)
        n.gate = EnableGate(0.25)
        n.input_error = lambda now: 'odom_invalid_or_timeout'
        n.was_active = False
        n.stop_until = None
        n.release_sent = True
        n.previous_tick = 9.98
        n.sequence = 0
        n.telemetry = None
        n.reference_subscription = SimpleNamespace(topic_name='/switch/safety/reference')
        n.reference = (9.95, self.message())
        diagnostics = []
        n.diag_pub = SimpleNamespace(publish=lambda msg: diagnostics.append(json.loads(msg.data)))

        with patch('time.monotonic', return_value=10.0):
            n.tick()

        self.assertFalse(diagnostics[0]['enable_requested'])
        self.assertEqual(diagnostics[0]['state'], 'disabled')
        self.assertEqual(diagnostics[0]['input_error'], 'odom_invalid_or_timeout')
        self.assertEqual(diagnostics[0]['reference_topic'], '/switch/safety/reference')
        self.assertEqual(diagnostics[0]['reference_input_speed'], 0.2)
        self.assertEqual(diagnostics[0]['reference_stamp_ns'], 10_000_000_000)
        self.assertAlmostEqual(diagnostics[0]['reference_receipt_age_s'], 0.05)


if __name__ == '__main__':
    unittest.main()
