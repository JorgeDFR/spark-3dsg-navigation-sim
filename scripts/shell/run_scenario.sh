#!/usr/bin/env bash
set -euo pipefail
exec ros2 run spark_navigation_sim scenario_runner "${1:?provide a scenario file}"
