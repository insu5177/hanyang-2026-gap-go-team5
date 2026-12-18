import math
import unittest
import numpy as np
from lidar_ftg.ftg_core import follow_gap


class FollowGapTest(unittest.TestCase):
    def setUp(self):
        self.angles = np.deg2rad(np.arange(-135, 136))
        self.kwargs = dict(
            angle_min=float(self.angles[0]),
            angle_increment=math.radians(1),
            range_min=0.05,
            range_max=10.0,
        )

    def calc(self, data):
        return follow_gap(data, **self.kwargs)

    def test_clear_path_is_straight(self):
        speed, steering = self.calc(np.full(self.angles.size, 5.0))
        self.assertEqual(speed, 0.30)
        self.assertLess(abs(steering), math.radians(2))

    def test_central_close_obstacle_stops(self):
        ranges = np.full(self.angles.size, 5.0)
        ranges[np.abs(self.angles) < math.radians(4)] = 0.4
        self.assertEqual(self.calc(ranges), (0.0, 0.0))

    def test_left_obstacle_steers_right(self):
        ranges = np.full(self.angles.size, 5.0)
        ranges[np.abs(self.angles - math.radians(25)) < math.radians(4)] = 1.0
        speed, steering = self.calc(ranges)
        self.assertGreater(speed, 0.0)
        self.assertLess(steering, 0.0)

    def test_right_obstacle_steers_left(self):
        ranges = np.full(self.angles.size, 5.0)
        ranges[np.abs(self.angles + math.radians(25)) < math.radians(4)] = 1.0
        speed, steering = self.calc(ranges)
        self.assertGreater(speed, 0.0)
        self.assertGreater(steering, 0.0)

    def test_all_invalid_stops(self):
        for value in (0.0, float('nan'), float('inf'), -1.0):
            with self.subTest(value=value):
                self.assertEqual(self.calc([value] * self.angles.size), (0.0, 0.0))

    def test_empty_stops(self):
        self.assertEqual(self.calc([]), (0.0, 0.0))

    def test_invalid_angles_stops(self):
        self.assertEqual(follow_gap([5.0] * 10, 0.0, 0.0), (0.0, 0.0))

    def test_missing_front_stops(self):
        self.assertEqual(follow_gap([5.0] * 20, math.radians(90), math.radians(1)), (0.0, 0.0))

    def test_output_is_bounded(self):
        for obstacle_angle in (-60, -25, 25, 60):
            ranges = np.full(self.angles.size, 5.0)
            ranges[np.abs(self.angles - math.radians(obstacle_angle)) < math.radians(4)] = 1.0
            speed, steer = self.calc(ranges)
            self.assertGreaterEqual(speed, 0.0)
            self.assertLessEqual(speed, 0.30)
            self.assertLessEqual(abs(steer), math.radians(20) + 1e-12)


if __name__ == '__main__':
    unittest.main()
