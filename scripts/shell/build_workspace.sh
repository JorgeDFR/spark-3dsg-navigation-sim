#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd "${ROS_WS:?}"
colcon list --base-paths /upstream/spot_tools/robot_executor_interface/robot_executor_msgs src
colcon build --merge-install \
  --base-paths /upstream/spot_tools/robot_executor_interface/robot_executor_msgs src \
  --packages-select robot_executor_msgs spark_navigation_sim \
  --cmake-args -DBUILD_TESTING=OFF
