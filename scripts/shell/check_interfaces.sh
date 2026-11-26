#!/usr/bin/env bash
set -euo pipefail
scratch=$(mktemp -d -t interfaces.XXXXXX)
mkdir "$scratch/report"
pid=
planner_pid=
cleanup() {
  local status=$?
  for process in "$pid" "$planner_pid"; do
    if [[ -n "$process" ]]; then
      kill "$process" 2>/dev/null || true
      wait "$process" 2>/dev/null || true
    fi
  done
  if (( status != 0 )); then
    for log in "$scratch/"*.log; do
      if [[ -f "$log" ]]; then
        printf '\n%s\n' "${log##*/}" >&2
        tail -n 25 "$log" >&2
      fi
    done
  fi
  if [[ ${SPARK_DIAGNOSTICS:-0} == 1 ]]; then
    mkdir -p /home/spark/output/diagnostics/interfaces
    local destination
    destination=$(mktemp -d -p /home/spark/output/diagnostics/interfaces interfaces.XXXXXX)
    for log in "$scratch/"*.log; do
      [[ ! -f "$log" ]] || cp -- "$log" "$destination/"
    done
    printf 'Diagnostics saved to %s\n' "$destination"
  fi
  rm -rf -- "$scratch"
}
trap cleanup EXIT

scenario=$(realpath scenarios/validation/corridor_checkpoints.yaml)
planner_config=$(realpath config/planner/static_navigation.yaml)
cd "$scratch"
timeout --kill-after=3s 50s ros2 run spark_navigation_sim executor "$scenario" \
  > "$scratch/executor.log" 2>&1 &
pid=$!
timeout --kill-after=3s 50s ros2 run omniplanner_ros omniplanner_node --ros-args \
  -r __ns:=/hilbert -r __node:=omniplanner_node \
  -p "plugin_config_path:=$planner_config" \
  -p enable_region_repair:=true -p region_indexed_feedback:=true \
  > "$scratch/planner.log" 2>&1 &
planner_pid=$!

for type in ActionMsg ActionSequenceMsg ActionResultMsg ActionDoneMsg; do
  ros2 interface show "robot_executor_msgs/msg/$type" > "$scratch/report/$type.msg"
done
for type in RegionPlanStatus RegionReplanRequest; do
  ros2 interface show "omniplanner_msgs/msg/$type" > "$scratch/report/$type.msg"
done
for attempt in {1..10}; do
  if timeout 4s ros2 node info --no-daemon /hilbert/nav_executor > "$scratch/report/node-info.txt" 2>&1 \
    && timeout 4s ros2 node info --no-daemon /hilbert/omniplanner_node > "$scratch/report/planner-node-info.txt" 2>&1; then
    timeout 5s ros2 topic list --no-daemon -t > "$scratch/report/topic-list.txt"
    report=$(mktemp -d -p /home/spark/output interfaces.XXXXXX)
    cp -- "$scratch/report/"* "$report/"
    printf '%s\n' "$report"
    exit 0
  fi
  kill -0 "$pid" "$planner_pid"
done
echo "Live executor or planner missing." >&2
exit 1
