import math
import unittest
from dataclasses import replace

from f1tenth_current_control.control import Gains, SpeedController, EnableGate, follow_path


class ControlTests(unittest.TestCase):
    def test_corner_cap_and_exit_recovery(self):
        c = SpeedController(Gains())
        for _ in range(300):
            d = c.step(1.0, 0.35, 0.1, 0.02)
            self.assertLessEqual(d['drive_current'], 1.0)
            self.assertFalse(d['drive_current'] and d['brake_current'])
        for _ in range(100):
            d = c.step(1.0, 0.0, 0.1, 0.02)
        self.assertAlmostEqual(d['drive_limit'], 3.0)
        self.assertGreater(d['drive_current'], 1.0)

    def test_new_corner_cap_overrides_current_slew(self):
        c = SpeedController(Gains())
        c.current = 3.0
        c.speed_reference = 1.0
        d = c.step(1.0, 0.35, 0, 0.02)
        self.assertLessEqual(d['drive_current'], 1.0)

    def test_saturation_does_not_windup(self):
        c = SpeedController(Gains())
        for _ in range(1000):
            c.step(1, 0.35, 0, 0.02)
        self.assertLess(abs(c.integral), 0.5)

    def test_unsaturated_integral_can_grow(self):
        c = SpeedController(replace(Gains(), current_slew=1000))
        c.speed_reference = 0.2
        c.step(0.2, 0, 0.1, 0.02)
        self.assertGreater(c.integral, 0)

    def test_reference_and_current_slew(self):
        c = SpeedController(Gains())
        d = c.step(10, 0.3, 0, 0.02)
        self.assertAlmostEqual(d['speed_reference'], 0.01)
        self.assertLessEqual(abs(d['signed_current']), 0.2)
        self.assertAlmostEqual(d['steering'], 0.016)

    def test_zero_target_brakes_then_releases(self):
        c = SpeedController(Gains())
        self.assertEqual(c.step(0, 0, 0.5, 0.02)['brake_current'], 1)
        d = c.step(0, 0, 0.02, 0.02)
        self.assertEqual(d['signed_current'], 0)
        self.assertEqual(c.integral, 0)

    def test_joystick_current_profile_boosts_blends_and_brakes(self):
        controller = SpeedController(
            replace(Gains(), speed_max=.85, startup_current=32., running_assist=14.,
                    drive_max=16., corner_min=14.)
        )
        first = controller.step(.425, 0., 0., .02)
        self.assertAlmostEqual(first['drive_current'], 3.2)
        for _ in range(12):
            output = controller.step(.425, 0., 0., .02)
        self.assertEqual(output['drive_current'], 32.)
        for _ in range(5):
            output = controller.step(.425, 0., .17, .02)
        self.assertAlmostEqual(output['drive_current'], 32. - 64. * .02)
        stop = controller.step(0., 0., .17, .02)
        self.assertEqual(stop['drive_current'], 0.)
        self.assertEqual(stop['brake_current'], 1.)

    def test_first_launch_command_uses_floor_then_returns_to_normal_ramp(self):
        gains = replace(Gains(), startup_current=32., startup_first_current=8., drive_max=16.)
        controller = SpeedController(gains)
        self.assertEqual(controller.step(1., 0., 0., .02)['drive_current'], 8.)
        self.assertAlmostEqual(controller.step(1., 0., 0., .02)['drive_current'], 11.2)
        self.assertEqual(controller.step(0., 0., 0., .02)['drive_current'], 0.)
        self.assertEqual(controller.step(1., 0., 0., .02)['drive_current'], 8.)

        limited = SpeedController(replace(gains, startup_current=6.))
        self.assertEqual(limited.step(1., 0., 0., .02)['drive_current'], 6.)

    def test_direct_profile_confirms_fresh_rolling_samples_before_taper(self):
        controller = SpeedController(
            replace(Gains(), startup_current=32., running_assist=14., drive_max=16.,
                    corner_min=14., startup_release_on_motion=True)
        )
        for _ in range(18):
            launch = controller.step(1., 0., 0., .02)
        self.assertEqual(launch['drive_current'], 32.)

        for _ in range(7):
            rolling = controller.step(1., 0., .319, .02, feedback_stamp_ns=20_000_000)
            self.assertEqual(rolling['drive_current'], 32.)
        stalled = controller.step(1., 0., 0., .02, feedback_stamp_ns=160_000_000)
        self.assertEqual(stalled['drive_current'], 32.)

        for stamp in range(180_000_000, 280_000_000, 20_000_000):
            rolling = controller.step(1., 0., .319, .02, feedback_stamp_ns=stamp)
            self.assertEqual(rolling['drive_current'], 32.)
        rolling = controller.step(1., 0., .319, .02, feedback_stamp_ns=280_000_000)
        self.assertAlmostEqual(rolling['drive_current'], 32. - 64. * .02)
        self.assertEqual(rolling['brake_current'], 0.)
        stopped = controller.step(0., 0., .319, .02, feedback_stamp_ns=300_000_000)
        self.assertEqual(stopped['drive_current'], 0.)
        self.assertEqual(stopped['brake_current'], 1.)

    def test_direct_profile_taper_cannot_extend_startup_deadline(self):
        controller = SpeedController(
            replace(Gains(), startup_current=32., running_assist=14., drive_max=16.,
                    corner_min=14., startup_release_on_motion=True)
        )
        for _ in range(43):
            controller.step(1., 0., 0., .02)
        for _ in range(5):
            output = controller.step(1., 0., .319, .02)
        self.assertGreater(output['drive_current'], 16.)
        controller.step(1., 0., .319, .02)
        output = controller.step(1., 0., .319, .02)
        self.assertLessEqual(output['drive_current'], 16.)

    def test_direct_profile_does_not_carry_positive_current_past_target(self):
        controller = SpeedController(replace(Gains(), startup_release_on_motion=True))
        controller.current = 3.
        controller.speed_reference = .5
        result = controller.step(.5, 0., .6, .02)
        self.assertEqual(result['drive_current'], 0.)
        self.assertGreater(result['brake_current'], 0.)

    def test_joystick_calibrated_crawl_uses_running_limit_at_start(self):
        gains = replace(Gains(), startup_current=32., startup_full_speed=.60,
                        running_assist=14., drive_max=16., startup_release_on_motion=True)
        for target, expected in ((.20, 16.), (.85, 32.)):
            controller = SpeedController(gains)
            for _ in range(12):
                result = controller.step(target, 0., 0., .02)
            self.assertEqual(result['drive_current'], expected)
        controller = SpeedController(gains)
        result = controller.step(.35, 0., .32, .02)
        self.assertEqual(result['brake_current'], 0.)
        self.assertGreater(result['drive_current'], 0.)

    def test_overspeed_generates_brake(self):
        c = SpeedController(Gains())
        d = c.step(0.5, 0, 1, 0.02)
        self.assertGreater(d['brake_current'], 0)
        self.assertEqual(d['drive_current'], 0)

    def test_invalid_inputs(self):
        c = SpeedController(Gains())
        for values in [(math.nan,0,0,0.02), (-1,0,0,0.02), (1,0,0,0)]:
            with self.assertRaises(ValueError):
                c.step(*values)
        with self.assertRaises(ValueError):
            Gains(corner_min=4)

    def test_disable_corner_cap_ablation(self):
        c = SpeedController(replace(Gains(), corner_enabled=False))
        d = c.step(1, 0.35, 0, 0.02)
        self.assertEqual(d['drive_limit'], 3)

    def test_timeout_requires_falling_and_rising_edge(self):
        g = EnableGate(0.25)
        g.enable(True, 0)
        self.assertTrue(g.check(0.1, None))
        self.assertFalse(g.check(0.3, None))
        g.enable(True, 0.31)
        self.assertFalse(g.check(0.31, None))
        g.enable(False, 0.32)
        g.enable(True, 0.33)
        self.assertTrue(g.check(0.33, None))

    def test_input_fault_does_not_auto_restart(self):
        g = EnableGate(1)
        g.enable(True, 0)
        self.assertFalse(g.check(0.1, 'odom_timeout'))
        g.enable(True, 0.2)
        self.assertFalse(g.check(0.2, None))


class PathTests(unittest.TestCase):
    def follow(self, points, x=0, y=0, yaw=0, speed=0.5):
        return follow_path(points, x, y, yaw, speed, 0.33, 0.5, 1.2, 0.4,
                           1.0, 0.8, 1.0, 0.12, 0.75)

    def test_straight(self):
        speed, steer = self.follow([(0,0), (2,0)])
        self.assertAlmostEqual(steer, 0)
        self.assertEqual(speed, 1)

    def test_left_and_right(self):
        self.assertGreater(self.follow([(0,0), (1,0.3), (2,1)])[1], 0)
        self.assertLess(self.follow([(0,0), (1,-0.3), (2,-1)])[1], 0)

    def test_endpoint_and_projection(self):
        self.assertEqual(self.follow([(0,0), (2,0)], x=1.95), (0,0))
        self.assertGreater(self.follow([(0,0),(0.01,0),(2,0)], x=0.4)[0], 0)

    def test_bad_paths(self):
        for points in [[(0,0)], [(0,0),(0,0)], [(0,0),(math.nan,0)], [(-2,0),(-1,0)]]:
            with self.assertRaises(ValueError):
                self.follow(points)
        with self.assertRaises(ValueError):
            self.follow([(0,0),(2,0)], y=2)

    def test_curve_speed_limit(self):
        speed, _ = self.follow([(0,0), (0.3,0), (0.3,0.3), (0.6,0.3)])
        self.assertLess(speed, 1)


if __name__ == '__main__':
    unittest.main()
