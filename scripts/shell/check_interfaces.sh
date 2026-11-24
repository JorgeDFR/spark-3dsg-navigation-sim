#!/usr/bin/env bash
set -euo pipefail
report=$(mktemp -d -p /home/spark/output interfaces.XXXXXX)
timeout --kill-after=3s 50s ros2 run spark_navigation_sim executor scenarios/validation/corridor_checkpoints.yaml \
  > "$report/executor.log" 2>&1 &
pid=$!
trap 'kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true' EXIT
for type in ActionMsg ActionSequenceMsg ActionResultMsg ActionDoneMsg; do
  ros2 interface show "robot_executor_msgs/msg/$type" > "$report/$type.msg"
done
for attempt in {1..10}; do
  if timeout 4s ros2 node info --no-daemon /hilbert/nav_executor > "$report/node-info.txt" 2>&1; then
    timeout 5s ros2 topic list --no-daemon -t > "$report/topic-list.txt"
    printf '%s\n' "$report"
    exit 0
  fi
  kill -0 "$pid"
done
echo "Live executor missing. See $report/executor.log" >&2
exit 1
