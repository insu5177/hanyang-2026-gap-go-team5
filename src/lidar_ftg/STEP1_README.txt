STEP 1 - configurable topics, no vehicle output

Based on user uploaded lidar_ftg(1).zip.
Place the contained lidar_ftg/ and test/ files inside your existing:
/home/kim/ydlidar_ros2_ws/src/lidar_ftg/

Replaces ONLY lidar_ftg/ftg_node.py, adds lidar_ftg/topic_guard.py and test/test_topic_guard.py.
Existing ftg_core.py, scan_test_publisher.py, setup.py and watchdog logic remain unchanged.

Defaults: scan_topic=/scan_test, command_topic=/lidar_cmd_test
Real LiDAR (after scan is working): -p scan_topic:=/scan -p command_topic:=/lidar_cmd
Publishing directly to /drive (or /car/drive) is blocked, including ROS remaps after topic resolution.
Simulation test input *_test -> non-test output is blocked.
NOT a substitute for a vehicle safety controller.

From package directory, offline tests: 
 python3 -m unittest discover -s test -p 'test_ftg_core.py' -v
 python3 -m unittest discover -s test -p 'test_topic_guard.py' -v

ROS2 runtime and build tests must be performed on the user's Ubuntu laptop.
