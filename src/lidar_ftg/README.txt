LiDAR FTG Starter - SAFE OFFLINE MATH TEST

Extract this archive into the EXISTING ROS 2 package folder:
  ~/ydlidar_ros2_ws/src/lidar_ftg/

The resulting two files should be:
  ~/ydlidar_ros2_ws/src/lidar_ftg/lidar_ftg/ftg_core.py
  ~/ydlidar_ros2_ws/src/lidar_ftg/test/test_ftg_core.py

From Ubuntu terminal run:
  cd ~/ydlidar_ros2_ws/src/lidar_ftg
  python3 -m unittest discover -s test -p 'test_ftg_core.py' -v

The code is only pure math for synthetic LaserScan arrays.
It does NOT create ROS publishers and CANNOT control a car.
Before real vehicle testing, develop a ROS adapter, verify parameters,
calibrate the steering convention and safety system, and run on a raised chassis.
