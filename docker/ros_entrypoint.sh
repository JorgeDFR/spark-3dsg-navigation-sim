#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
for workspace in "$ROS_MSGS_WS" "$GRAPH_WS" "$PLANNER_WS" "$VISUALIZATION_WS" "$RVIZ_PANEL_WS" "$ROS_WS"; do
  source "$workspace/install/local_setup.bash"
done
# Compose removes this container and its scratch when the command exits.
scratch=$(mktemp -d /tmp/spark-nav.XXXXXX)
export TMPDIR="$scratch/tmp"
export ROS_HOME="$scratch/ros"
export ROS_LOG_DIR="$ROS_HOME/log"
export XDG_CACHE_HOME="$scratch/cache"
export XDG_CONFIG_HOME="$scratch/config"
mkdir -p "$TMPDIR" "$ROS_LOG_DIR" "$XDG_CACHE_HOME" "$XDG_CONFIG_HOME"
exec "$@"
