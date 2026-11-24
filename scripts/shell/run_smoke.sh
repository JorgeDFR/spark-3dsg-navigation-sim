#!/usr/bin/env bash
set -euo pipefail
for scenario in corridor_checkpoints corridor_closure inspect_and_relocate; do
  timeout --kill-after=5s 60s bash scripts/shell/run_scenario.sh "scenarios/validation/${scenario}.yaml" --visualization none
done
