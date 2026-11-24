#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd "${ROS_WS:?}"
source "${ROS_MSGS_WS:?}/install/local_setup.bash"
colcon list --base-paths src
colcon build --merge-install \
  --base-paths src \
  --packages-select spark_navigation_sim \
  --cmake-args -DBUILD_TESTING=OFF
