import csv
import json
import math
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


def read_json(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize(("name", "status", "success"), [
    ("static_follow", "SUCCESS", True),
    ("blocked_route", "FAILED", False),
])
def test_ros_scenario_artifacts(tmp_path, name, status, success):
    process = subprocess.run(
        ["ros2", "run", "spark_navigation_sim", "scenario_runner",
         f"scenarios/{name}.yaml", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=35,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    run, = (tmp_path / "runs").iterdir()
    assert {path.name for path in run.iterdir()} == {
        "resolved_scenario.yaml", "resolved_world.yaml", "resolved_actions.yaml",
        "source_graph.sha256", "upstream_versions.json", "run_metadata.json",
        "world_events.jsonl", "plan_events.jsonl", "executed_actions.jsonl",
        "robot_poses.csv", "metrics.json", "result.json", "logs",
    }
    result = read_json(run / "result.json")
    assert result["scenario_outcome"] == "PASS"
    assert result["terminal_status"] == status
    assert result["mission_completion_success"] is success
    metrics = read_json(run / "metrics.json")
    assert metrics["plan_count"] == metrics["action_result_counts"][status] == 1
    assert metrics["distance_traveled_m"] > 0
    with (run / "robot_poses.csv").open() as stream:
        poses = [(float(row["x"]), float(row["y"])) for row in csv.DictReader(stream)]
    assert poses[0] == (0, 0)
    assert all(math.dist(a, b) <= 0.05 + 1e-9 for a, b in zip(poses, poses[1:]))
    if success:
        assert poses[-1] == (1, 1)
        assert metrics["distance_traveled_m"] == pytest.approx(2)
    else:
        assert 0 < poses[-1][1] < 1
        assert poses[-1] == poses[-2]
        assert metrics["collision_attempts_prevented"] == 1
        assert metrics["disturbance_to_stop_s"] == 0
