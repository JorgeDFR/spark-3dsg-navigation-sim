#!/usr/bin/env bash
set -eo pipefail
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source "${ROS_WS}/install/local_setup.bash"
if [[ -n ${GRAPH_WS:-} ]]; then
  source "${GRAPH_WS}/install/local_setup.bash"
fi
if [[ -n ${PLANNER_WS:-} ]]; then
  source "${PLANNER_WS}/install/local_setup.bash"
fi
exec "$@"
