#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source build/tea-ros-install/setup.bash
exec ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node --ros-args \
  -r __node:=ydlidar_ros2_driver_node \
  --params-file "$(ros2 pkg prefix --share ydlidar_ros2_driver)/params/TEA.yaml"
