#!/usr/bin/env bash
set -euo pipefail
for scenario in static_follow blocked_route; do
  timeout --kill-after=5s 40s bash scripts/shell/run_scenario.sh "scenarios/${scenario}.yaml"
done
