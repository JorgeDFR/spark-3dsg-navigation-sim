"""Structured run artifacts with explicit scenario and mission outcomes."""

import csv
import json
import os
import sys
import time
from collections import Counter
from dataclasses import asdict
from datetime import datetime, timezone
from math import dist
from pathlib import Path
from uuid import uuid4

import yaml

from ..domain.motion import STEP, Simulation
from .scenario_schema import Scenario


def write_json(path: Path, data: dict) -> None:
    path.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def write_jsonl(path: Path, rows) -> None:
    with path.open("w", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, sort_keys=True) + "\n")


class RunRecorder:
    def __init__(self, output: Path, root: Path, scenario: Scenario):
        self.started = time.monotonic()
        self.scenario = scenario
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.directory = output / "runs" / f"{scenario.data['scenario_id']}__{stamp}_{uuid4().hex}"
        self.directory.mkdir(parents=True)
        (self.directory / "logs").mkdir()
        for name, data in (
            ("scenario", scenario.data), ("world", scenario.world_data),
            ("actions", scenario.actions_data),
        ):
            (self.directory / f"resolved_{name}.yaml").write_text(
                yaml.safe_dump(data), encoding="utf-8"
            )
        lock = root / "dependencies/locks/v1.lock.repos"
        write_json(self.directory / "upstream_versions.json", yaml.safe_load(lock.read_text()))
        (self.directory / "source_graph.sha256").write_text(
            "# No source graph in executor_only mode\n", encoding="utf-8"
        )
        write_json(self.directory / "run_metadata.json", {
            "command": sys.argv, "mode": scenario.data["mode"], "backend": "nav_only",
            "seed": scenario.data["seed"], "ros_distro": os.getenv("ROS_DISTRO"),
        })
        self.trace = (self.directory / "robot_poses.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.trace)
        self.writer.writerow(("tick", "elapsed_s", "x", "y", "yaw"))

    def pose(self, sim: Simulation) -> None:
        self.writer.writerow((sim.tick, round(sim.tick * STEP, 9), *sim.point, sim.yaw))

    def close(self, sim: Simulation, outcome: dict) -> None:
        self.trace.close()
        write_jsonl(self.directory / "world_events.jsonl", sim.world_events)
        write_jsonl(self.directory / "plan_events.jsonl", sim.plan_events)
        write_jsonl(self.directory / "executed_actions.jsonl", map(asdict, sim.results))
        counts = Counter(result.status for result in sim.results)
        robot = sim.world.robot
        write_json(self.directory / "metrics.json", {
            "scenario_outcome": outcome["scenario_outcome"],
            "reason": outcome["reason"],
            "mission_completion_success": outcome["mission_completion_success"],
            "action_result_counts": {key: counts[key] for key in ("SUCCESS", "FAILED", "PREEMPTED")},
            "distance_traveled_m": sim.distance,
            "simulated_elapsed_s": round(sim.tick * STEP, 9),
            "runtime_elapsed_s": time.monotonic() - self.started,
            "start_position_error_m": 0.0,
            "goal_position_error_m": dist(sim.point, self.scenario.plan.actions[-1].points[-1]),
            "start_to_end_displacement_m": dist(robot.initial, sim.point),
            "waypoint_tolerance_m": robot.tolerance,
            "collision_attempts_prevented": sim.prevented,
            "invalid_plan_attempts": sim.invalid,
            "plan_count": len(sim.seen),
            "disturbance_to_stop_s": (
                round((sim.stopped_tick - sim.disturbance_tick) * STEP, 9)
                if sim.disturbance_tick is not None else None
            ),
        })
        write_json(self.directory / "result.json", outcome)
