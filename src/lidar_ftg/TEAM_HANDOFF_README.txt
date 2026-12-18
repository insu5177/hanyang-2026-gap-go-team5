FTG ROS 2 Controller Team Handoff — 2026-11-19
=================================================
Source: original user-provided lidar_ftg(1).zip plus STEP1 topic patch.
ROS 2 Humble / Ubuntu 22.04 / Python package lidar_ftg

CURRENT INTERFACE (default, TEST ONLY):
  Subscribe: /scan_test, sensor_msgs/msg/LaserScan
  Publish:   /lidar_cmd_test, ackermann_msgs/msg/AckermannDriveStamped
  drive.speed: recommended speed in m/s (nominal values 0 / 0.15 / 0.30)
  drive.steering_angle: recommended steering in radians (clamped within +/-20 deg)

PLANNED REAL-LIDAR INTERFACE (NOT YET VALIDATED):
  ROS parameter scan_topic:=/scan
  ROS parameter command_topic:=/lidar_cmd
  /scan is to come from YDLIDAR TEA driver after driver issue fixed.

SAFETY / OWNERSHIP:
  This package outputs ONLY recommended commands; controller team owns final /drive.
  Topic guard blocks output to /drive (also e.g. /car/drive) and
  *_test input to non-test output, checking resolved topic names as well.
  This is a configuration safeguard, not complete vehicle safety control.
  If no LaserScan for >1.5 s, FTG publishes speed=0, steering=0 repeatedly
  at 0.2 s watchdog timer intervals; controller must independently implement
  its own scan/command freshness safety and final actuation gating.
  Synthetic scanner is TEST ONLY and must not drive the car.
  Driver connection does NOT yet produce real /scan.
  Do not activate motors or relay synthetic commands to /drive during testing.

PACKAGE FILES:
  lidar_ftg/ftg_core.py          - pure FTG decision logic (unchanged)
  lidar_ftg/ftg_node.py          - ROS2 node, topic parameters + watchdog
  lidar_ftg/topic_guard.py       - topic configuration validation
  lidar_ftg/scan_test_publisher.py - synthetic LaserScan publisher
  test/test_ftg_core.py         - original logic unit tests
  test/test_topic_guard.py      - added topic guard unit tests
  setup.py / package.xml        - ROS2 Python package metadata

STATUS / TESTING:
  Previous user's Ubuntu: baseline ROS2 build + synthetic scan commands +
  watchdog loss and recovery passed BEFORE the STEP1 patch.
  Baseline pure-logic tests passed; patch tests run offline here.
  STEP1 merged package has NOT been built or executed with ROS2 on user's Ubuntu.
  TEA LiDAR ping, TCP 8090 and sensor status command worked; no /scan yet.
  Controller team should coordinate the eventual /lidar_cmd subscription and
  agreed interface before integrating. Do NOT assume correct servo sign,
  steering geometry, coordinate frame, QoS or physical safety thresholds.

CHECKING LOCALLY (no car motion):
  python3 -m unittest discover -s test -p 'test_ftg_core.py' -v
  python3 -m unittest discover -s test -p 'test_topic_guard.py' -v

Compatibility prerequisites: ROS 2 Humble with rclpy, sensor_msgs,
ackermann_msgs; Python3 numpy; ROS package rebuild required after update.
