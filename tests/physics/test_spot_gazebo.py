"""Acceptance gates for measured Gazebo leg and arm motion on an empty floor."""

import csv
import json
import os
from itertools import pairwise
from math import cos, dist, sin
from pathlib import Path
import subprocess
from xml.etree import ElementTree as ET

import pytest
import yaml

from spark_navigation_sim.io.graph_io import load_snapshot, validate_world_binding
from spark_navigation_sim.io.scenario_schema import load_scenario

ROOT = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.physics


@pytest.mark.parametrize(("scenario", "statuses", "method"), [
    ("corridor_checkpoints", ["SUCCESS"] * 6, None),
    ("corridor_closure", ["SUCCESS"] * 4 + ["FAILED", "PREEMPTED"], None),
    ("inspect_and_relocate", ["SUCCESS"] * 12, None),
    ("walk_and_turn", ["SUCCESS"] * 4, None),
    ("carry_low", ["SUCCESS"] * 3, None),
    ("carry_elevated", ["SUCCESS"] * 3, None),
    ("spline_loop", ["SUCCESS"], "bezier"),
    ("spline_loop", ["SUCCESS"], "bspline"),
])
def test_spot_physical_feedback(scenario, statuses, method, tmp_path):
    follower = ["--path-follower", method, "--smoothness", "1"] if method else []
    process = subprocess.run(
        ["ros2", "run", "spark_navigation_sim", "scenario_runner",
         f"scenarios/validation/{scenario}.yaml", "--simulator", "physics",
         "--visualization", "none", "--output", str(tmp_path), *follower],
        cwd=ROOT, capture_output=True, text=True, timeout=950,
        env={**os.environ, "SPARK_DIAGNOSTICS": "1"},
    )
    directory, = (tmp_path / "runs").iterdir()
    assert process.returncode == 0, process.stdout + process.stderr + f"\nRun artifacts: {directory}"
    result = json.loads((directory / "result.json").read_text())
    feedback = json.loads((directory / "gazebo/feedback.json").read_text())
    assert result["scenario_outcome"] == "PASS"
    assert result["mission_completion_success"] is ("FAILED" not in statuses)
    assert feedback["gait"] == "champ"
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
    metrics = json.loads((directory / "metrics.json").read_text())
    tolerance = metrics["waypoint_tolerance_m"]
    minimum_distance = 0.0
    for action, row in zip(actions, results, strict=True):
        if action["action_type"] == "FOLLOW" and row["status"] == "SUCCESS":
            path = [[point["x"], point["y"]] for point in action["path"]]
            assert row["reached"] == path
            # Arrival at either end of a segment can be within a waypoint radius.
            minimum_distance += sum(max(0.0, dist(start, end) - 2 * tolerance)
                                    for start, end in pairwise(path))
    assert 0.0 < minimum_distance <= metrics["distance_traveled_m"]
    assert sum(high - low > 0.04 for name, (low, high) in ranges.items() if name.endswith("_knee")) >= 2
    if scenario == "corridor_checkpoints":
        assert metrics["goal_position_error_m"] <= 0.09
    elif scenario == "corridor_closure":
        assert result["reason"] == "blocked_path"
        checkpoint = actions[3]["path"][-1]
        with (directory / "robot_poses.csv").open() as stream:
            last = list(csv.DictReader(stream))[-1]
        assert dist((float(last["x"]), float(last["y"])), (checkpoint["x"], checkpoint["y"])) <= 0.10
        assert metrics["collision_attempts_prevented"] == 1
    elif scenario == "walk_and_turn":
        with (directory / "robot_poses.csv").open() as stream:
            poses = [(float(row["x"]), float(row["y"]), float(row["yaw"])) for row in csv.DictReader(stream)]
        assert any(dist((x, y), (1.0, 0.0)) < 0.15 and sin(yaw) > 0.97 for x, y, yaw in poses)
        assert dist(poses[-1][:2], (1.0, 1.0)) < 0.15
        assert cos(poses[-1][2]) < -0.97
    elif scenario == "spline_loop":
        config = load_scenario(ROOT / "scenarios/validation/spline_loop.yaml")
        graph, _ = load_snapshot(config.graph_path)
        validate_world_binding(graph, config.world_data, "MESH_PLACES")
        assert feedback["spline_turns_completed"] > 0
        assert metrics["goal_position_error_m"] <= 0.09
    else:
        pick, place = feedback["manipulation"]
        assert [pick["action"], place["action"]] == ["PICK", "PLACE"]
        for sample in (pick, place):
            if scenario == "carry_elevated":
                assert sample["commanded_crouch_m"] == 0.0
                assert abs(sample["start_body_height_m"] - sample["approach_body_height_m"]) < 0.02
            elif scenario == "carry_low":
                assert sample["commanded_crouch_m"] == pytest.approx(0.08)
                assert 0.05 < sample["grasp_height_m"] < 0.10
                assert sample["start_body_height_m"] - sample["approach_body_height_m"] == pytest.approx(
                    0.08, abs=0.025
                )
                assert sample["finish_body_height_m"] == pytest.approx(sample["start_body_height_m"], abs=0.025)
            else:
                assert sample["commanded_crouch_m"] >= 0.03
                assert sample["start_body_height_m"] - sample["approach_body_height_m"] >= 0.015
                assert sample["finish_body_height_m"] - sample["approach_body_height_m"] >= 0.015
        assert pick["finish_grasp_height_m"] - pick["finish_body_height_m"] >= 0.18
        placement = next(action for action in actions if action["action_type"] == "PLACE")
        object_id = placement["object_id"]
        goal = [placement["target"][axis] for axis in "xyz"]
        assert sum(high - low > 0.1 for name, (low, high) in ranges.items() if name.startswith("arm_")) >= 3
        low, high = ranges["arm_f1x"]
        assert high - low > 0.5
        state = json.loads((directory / "task_state.json").read_text())
        assert state["held_object"] is None
        assert state["inspected"] == (["o363", "o372", "o380"] if scenario == "inspect_and_relocate" else [])
        assert state["objects"][object_id] == goal
