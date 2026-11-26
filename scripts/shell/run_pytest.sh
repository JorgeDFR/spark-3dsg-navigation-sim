#!/usr/bin/env bash
set -euo pipefail
suite="${1:?provide a suite name}"
shift
scratch=$(mktemp -d -t "$suite.XXXXXX")
trap 'rm -rf -- "$scratch"' EXIT

status=0
python3 -m pytest -p no:cacheprovider -q --basetemp="$scratch/results" "$@" || status=$?
if [[ ${SPARK_DIAGNOSTICS:-0} == 1 ]]; then
  mkdir -p /home/spark/output/diagnostics/tests
  destination=$(mktemp -d -p /home/spark/output/diagnostics/tests "$suite.XXXXXX")
  if [[ -d "$scratch/results" ]]; then
    cp -a "$scratch/results" "$destination/"
  fi
  if [[ -d "${ROS_LOG_DIR:-}" ]]; then
    cp -a "$ROS_LOG_DIR" "$destination/ros-logs"
  fi
  printf 'Diagnostics saved to %s\n' "$destination"
fi
exit "$status"
