"""Offline topic-configuration safety tests; no ROS installation required."""

import unittest
from lidar_ftg.topic_guard import validate_topics


class TopicGuardTests(unittest.TestCase):
    def test_original_defaults(self):
        self.assertEqual(
            validate_topics('/scan_test', '/lidar_cmd_test'),
            ('/scan_test', '/lidar_cmd_test')
        )

    def test_real_scan_recommendations(self):
        self.assertEqual(
            validate_topics('/scan', '/lidar_cmd'),
            ('/scan', '/lidar_cmd')
        )

    def test_absolute_drive_denied(self):
        for topic in ('/drive', '/vehicle/drive'):
            with self.subTest(topic=topic):
                with self.assertRaises(ValueError):
                    validate_topics('/scan', topic)

    def test_test_scan_cannot_feed_real_command(self):
        with self.assertRaises(ValueError):
            validate_topics('/scan_test', '/lidar_cmd')

    def test_nested_test_topic_cannot_feed_real_command(self):
        with self.assertRaises(ValueError):
            validate_topics('/lab/scan_test', '/lidar_cmd')

    def test_unrelated_test_output_is_allowed(self):
        self.assertEqual(
            validate_topics('/scan_test', '/simulation/recommendation_test'),
            ('/scan_test', '/simulation/recommendation_test')
        )

    def test_bad_topic_names_denied(self):
        for topic in ('scan', '/', '', '/scan/', '/scan//a', '/foo-bar', 42):
            with self.subTest(topic=topic):
                with self.assertRaises(ValueError):
                    validate_topics(topic, '/lidar_cmd_test')

    def test_same_topics_denied(self):
        with self.assertRaises(ValueError):
            validate_topics('/same', '/same')


if __name__ == '__main__':
    unittest.main()
