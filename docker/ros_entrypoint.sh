#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
for workspace in "$ROS_MSGS_WS" "$GRAPH_WS" "$PLANNER_WS" "$VISUALIZATION_WS" "$RVIZ_PANEL_WS" "$ROS_WS"; do
  source "$workspace/install/local_setup.bash"
done
exec "$@"
