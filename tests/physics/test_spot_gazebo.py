"""Acceptance gates for measured Gazebo leg and arm motion on an empty floor."""

import csv
import json
import os
from math import dist
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.physics


@pytest.mark.parametrize(("scenario", "statuses"), [
    ("corridor_checkpoints", ["SUCCESS"] * 7),
    ("corridor_closure", ["SUCCESS"] * 4 + ["FAILED"] + ["PREEMPTED"] * 2),
    ("inspect_and_relocate", ["SUCCESS"] * 12),
])
def test_spot_physical_feedback(scenario, statuses, tmp_path):
    process = subprocess.run(
        ["ros2", "run", "spark_navigation_sim", "scenario_runner",
         f"scenarios/validation/{scenario}.yaml", "--simulator", "physics",
         "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=950,
        env={**os.environ, "SPARK_DIAGNOSTICS": "1"},
    )
    directory, = (tmp_path / "runs").iterdir()
    assert process.returncode == 0, process.stdout + process.stderr + f"\nRun artifacts: {directory}"
    result = json.loads((directory / "result.json").read_text())
    feedback = json.loads((directory / "gazebo/feedback.json").read_text())
    assert result["scenario_outcome"] == "PASS"
    assert result["mission_completion_success"] is ("FAILED" not in statuses)
    assert feedback["odom_samples"] > 10
    assert feedback["odom_frame"] == "hilbert/gazebo_floor"
    assert feedback["map_frame"] == "hilbert/map"
    assert {path.name for path in (directory / "gazebo").iterdir()} == {"feedback.json"}
    world = ET.parse(tmp_path / "diagnostics" / "runs" / directory.name / "gazebo/world.sdf")
    assert [model.get("name") for model in world.findall("world/model")] == ["floor"]
    ranges = feedback["joint_ranges_rad"]
    actions = yaml.safe_load((directory / "resolved_actions.yaml").read_text())["actions"]
    results = [json.loads(line) for line in (directory / "executed_actions.jsonl").read_text().splitlines()]
    assert [row["status"] for row in results] == statuses
    for action, row in zip(actions, results):
        if action["action_type"] == "FOLLOW" and row["status"] == "SUCCESS":
            assert row["reached"] == [[point["x"], point["y"]] for point in action["path"]]
    assert sum(high - low > 0.04 for name, (low, high) in ranges.items() if name.endswith("_knee")) >= 2
    metrics = json.loads((directory / "metrics.json").read_text())
    if scenario == "corridor_checkpoints":
        assert metrics["distance_traveled_m"] >= 10
        assert metrics["goal_position_error_m"] <= 0.09
    elif scenario == "corridor_closure":
        assert result["reason"] == "blocked_path"
        assert metrics["distance_traveled_m"] >= 5.5
        checkpoint = actions[3]["path"][-1]
        with (directory / "robot_poses.csv").open() as stream:
            last = list(csv.DictReader(stream))[-1]
        assert dist((float(last["x"]), float(last["y"])), (checkpoint["x"], checkpoint["y"])) <= 0.10
        assert metrics["collision_attempts_prevented"] == 1
    else:
        assert metrics["distance_traveled_m"] >= 8.5
        placement = next(action for action in actions if action["action_type"] == "PLACE")
        object_id = placement["object_id"]
        goal = [placement["target"][axis] for axis in "xyz"]
        assert sum(high - low > 0.1 for name, (low, high) in ranges.items() if name.startswith("arm_")) >= 3
        low, high = ranges["arm_f1x"]
        assert high - low > 0.5
        state = json.loads((directory / "task_state.json").read_text())
        assert state["held_object"] is None
        assert state["inspected"] == ["o363", "o372", "o380"]
        assert state["objects"][object_id] == goal
