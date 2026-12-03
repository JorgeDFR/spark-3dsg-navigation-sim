import csv
import json
import math
import os
import re
import signal
import subprocess
import time
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def read_json(path):
    return json.loads(path.read_text())


@pytest.mark.parametrize(("name", "status", "success"), [
    ("corridor_checkpoints", "SUCCESS", True),
    ("corridor_closure", "FAILED", False),
])
def test_ros_scenario_artifacts(tmp_path, name, status, success):
    process = subprocess.run(
        ["ros2", "run", "spark_navigation_sim", "scenario_runner",
         f"scenarios/validation/{name}.yaml", "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=60,
        env={**os.environ, "SPARK_DIAGNOSTICS": "0" if success else "1"},
    )
    assert process.returncode == 0, process.stdout + process.stderr
    run, = (tmp_path / "runs").iterdir()
    files = {
        "resolved_scenario.yaml", "resolved_world.yaml", "resolved_actions.yaml",
        "run_metadata.json", "executed_actions.jsonl", "robot_poses.csv", "metrics.json", "result.json",
    }
    if not success:
        files.add("world_events.jsonl")
    assert {path.name for path in run.iterdir()} == files
    metadata = read_json(run / "run_metadata.json")
    assert len(metadata["source_graph"]["sha256"]) == 64
    assert Path(metadata["source_graph"]["path"]).is_file()
    assert "repositories" in metadata["upstream_versions"]["core"]
    diagnostics = tmp_path / "diagnostics"
    if success:
        assert not diagnostics.exists()
    else:
        assert (diagnostics / "runs" / run.name / "plan_events.jsonl").is_file()
    result = read_json(run / "result.json")
    assert result["scenario_outcome"] == "PASS"
    assert result["terminal_status"] == status
    assert result["mission_completion_success"] is success
    metrics = read_json(run / "metrics.json")
    assert metrics["plan_count"] == 1
    assert metrics["distance_traveled_m"] > 0
    with (run / "robot_poses.csv").open() as stream:
        poses = [(float(row["x"]), float(row["y"])) for row in csv.DictReader(stream)]
    actions = yaml.safe_load((run / "resolved_actions.yaml").read_text())["actions"]
    paths = [[(point["x"], point["y"]) for point in action["path"]] for action in actions]
    assert poses[0] == paths[0][0]
    assert all(math.dist(a, b) <= 0.05 + 1e-9 for a, b in zip(poses, poses[1:]))
    if success:
        assert poses[-1] == paths[-1][-1]
        assert metrics["distance_traveled_m"] == pytest.approx(
            sum(math.dist(a, b) for path in paths for a, b in zip(path, path[1:]))
        )
    else:
        assert poses[-1] == poses[-2] == paths[3][-1]
        assert metrics["distance_traveled_m"] == pytest.approx(
            sum(math.dist(a, b) for path in paths[:4] for a, b in zip(path, path[1:]))
        )
        assert metrics["collision_attempts_prevented"] == 1
        assert metrics["disturbance_to_stop_s"] > 0
    results = [json.loads(line)["status"] for line in (run / "executed_actions.jsonl").read_text().splitlines()]
    expected = ["SUCCESS"] * 6 if success else ["SUCCESS"] * 4 + ["FAILED", "PREEMPTED"]
    assert results == expected
    assert metrics["action_result_counts"] == {
        status: expected.count(status) for status in ("SUCCESS", "FAILED", "PREEMPTED")
    }


def test_mixed_action_scenario_over_ros(tmp_path):
    process = subprocess.run(
        ["ros2", "run", "spark_navigation_sim", "scenario_runner",
         "scenarios/validation/inspect_and_relocate.yaml", "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=70,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    run, = (tmp_path / "runs").iterdir()
    assert read_json(run / "result.json")["mission_completion_success"]
    results = [json.loads(line) for line in (run / "executed_actions.jsonl").read_text().splitlines()]
    assert all(row["status"] == "SUCCESS" for row in results)
    assert [row["action_type"] for row in results] == [
        "FOLLOW", "FOLLOW", "GAZE", "FOLLOW", "GAZE", "PICK",
        "FOLLOW", "FOLLOW", "GAZE", "FOLLOW", "PLACE", "GAZE",
    ]
    world = yaml.safe_load((run / "resolved_world.yaml").read_text())
    actions = yaml.safe_load((run / "resolved_actions.yaml").read_text())["actions"]
    state = read_json(run / "task_state.json")
    assert state["held_object"] is None
    placement = next(action for action in actions if action["action_type"] == "PLACE")
    object_id = placement["object_id"]
    assert state["inspected"] == ["o363", "o372", "o380"]
    assert actions[-1]["target"] == placement["target"]
    expected = {name: [point[axis] for axis in "xyz"] for name, point in world["objects"].items()}
    expected[object_id] = [placement["target"][axis] for axis in "xyz"]
    assert state["objects"] == expected


def test_sigint_records_interrupted_action_and_exits(tmp_path):
    log_path = tmp_path / "terminal.log"
    with log_path.open("w") as terminal:
        process = subprocess.Popen(
            ["bash", "scripts/shell/run_scenario.sh", "scenarios/validation/corridor_checkpoints.yaml",
             "--visualization", "none", "--output", str(tmp_path)],
            cwd=ROOT, stdout=terminal, stderr=subprocess.STDOUT,
        )
        try:
            deadline = time.monotonic() + 15
            # A completed first step shows that the executor accepted the route.
            while not re.search(r"\b1/\d+\s+SUCCESS\s+FOLLOW\b", log_path.read_text()):
                assert process.poll() is None and time.monotonic() < deadline, log_path.read_text()
                time.sleep(0.02)
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=10) == 130, log_path.read_text()
        finally:
            if process.poll() is None:
                process.kill()
                process.wait()
    directory, = (tmp_path / "runs").iterdir()
    assert read_json(directory / "result.json") == {
        "scenario_outcome": "ERROR", "reason": "interrupted",
        "terminal_status": "PREEMPTED", "mission_completion_success": False,
    }


@pytest.mark.parametrize(("visualization", "exit_status"), [("none", 1), ("rviz", 0)])
def test_scenario_timeout_reports_result_without_log_tails(monkeypatch, tmp_path, capsys, visualization, exit_status):
    from spark_navigation_sim.io.scenario_schema import load_scenario
    from spark_navigation_sim.ros import scenario_runner

    scenario = load_scenario(ROOT / "tests/fixtures/scenarios/static_follow.yaml", visualization=visualization)
    scenario = replace(scenario, max_ticks=2, data={**scenario.data, "max_duration_s": 0.2})
    outcomes = []
    printed_log_tails = []

    @contextmanager
    def visualized(*args, **kwargs):
        yield SimpleNamespace(
            wait_for_attempt=lambda *_: not outcomes,
            check_running=lambda: None,
            finish=outcomes.append,
        ) if visualization == "rviz" else None

    monkeypatch.setattr(scenario_runner, "visualized", visualized)
    monkeypatch.setattr(scenario_runner, "show_log_tails", printed_log_tails.append)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    options = SimpleNamespace(root=ROOT, output=tmp_path)
    assert scenario_runner.run(scenario, options) == exit_status

    directory, = (tmp_path / "runs").iterdir()
    result = read_json(directory / "result.json")
    assert result == {
        "scenario_outcome": "FAIL", "reason": "scenario_timeout",
        "terminal_status": "FAILED", "mission_completion_success": False,
    }
    if visualization == "rviz":
        assert outcomes == [result]
    assert not printed_log_tails
    assert re.search(r"FAIL\s+scenario timeout", capsys.readouterr().out)


def test_interactive_stop_and_retry_keep_separate_attempt_records(monkeypatch, tmp_path):
    from rclpy.qos import DurabilityPolicy, QoSProfile

    from spark_navigation_sim.io.scenario_schema import load_scenario
    from spark_navigation_sim.ros import scenario_runner, visualization
    from spark_navigation_sim.ros.visualization import RunControl

    scenario = load_scenario(ROOT / "tests/fixtures/scenarios/static_follow.yaml", visualization="rviz")
    outcomes = []
    printed_log_tails = []

    @contextmanager
    def panel(_scenario, _options, driver, _executor, robot, directory):
        assert not directory.is_relative_to(tmp_path)
        (directory / "simulation.rviz").write_text("test viewer config")
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        control = RunControl(driver, "test_panel", qos)
        control.rviz = SimpleNamespace(poll=lambda: 0 if len(outcomes) == 2 else None)
        control.state = "idle"
        control.on_start(None)
        finish = control.finish

        def after_attempt(outcome):
            finish(outcome)
            outcomes.append(outcome)
            if len(outcomes) == 1:
                control.on_retry(None)

        def stop_first_attempt():
            if not outcomes and robot.sim.tick >= 2:
                control.on_stop(None)

        driver.create_timer(0.05, stop_first_attempt)
        control.finish = after_attempt
        yield control

    monkeypatch.setattr(visualization, "rviz_session", panel)
    monkeypatch.setattr(scenario_runner, "show_log_tails", printed_log_tails.append)
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "ros_logs"))
    options = SimpleNamespace(root=ROOT, output=tmp_path, visualization_timeout=15)
    assert scenario_runner.run(scenario, options) == 0
    assert [outcome["reason"] for outcome in outcomes] == ["simulation_stopped", "waypoints_reached"]
    assert [outcome["scenario_outcome"] for outcome in outcomes] == ["STOPPED", "PASS"]
    assert outcomes[0]["terminal_status"] == "PREEMPTED"
    assert not printed_log_tails
    assert not list(tmp_path.glob(".viewer-*"))
    assert not (tmp_path / "viewers").exists()
    first, second = sorted((tmp_path / "runs").iterdir())
    first_actions, second_actions = [
        yaml.safe_load((run / "resolved_actions.yaml").read_text()) for run in (first, second)
    ]
    assert first_actions["plan_id"] != second_actions["plan_id"]
    for run in (first, second):
        with (run / "robot_poses.csv").open() as stream:
            pose = next(csv.DictReader(stream))
        assert (int(pose["tick"]), float(pose["x"]), float(pose["y"])) == (0, 0, 0)
