#!/usr/bin/env bash
set -euo pipefail
: "${1:?provide a scenario file}"
exec python3 -m spark_navigation_sim.ros.scenario_runner "$@"
