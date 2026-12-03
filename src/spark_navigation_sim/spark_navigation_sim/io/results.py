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


def locked_repositories(root: Path, feature: str) -> dict:
    path = root / "dependencies" / feature / "sources.lock.repos"
    return yaml.safe_load(path.read_text(encoding="utf-8"))["repositories"]


class RunRecorder:
    def __init__(self, output: Path, root: Path, scenario: Scenario, *, scratch: Path | None = None, chat=False):
        self.started = time.monotonic()
        self.plan = scenario.plan
        self.planning = []
        self.compiled_plans = []
        self.scratch = scratch
        self.start_position_error = 0.0
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.directory = output / "runs" / f"{scenario.data['scenario_id']}__{stamp}_{uuid4().hex}"
        self.directory.mkdir(parents=True)
        if scratch is not None:
            (scratch / "logs").mkdir(parents=True)
        for name, data in (
            ("scenario", scenario.data), ("world", scenario.world_data), ("actions", scenario.actions_data),
        ):
            if data is not None:
                (self.directory / f"resolved_{name}.yaml").write_text(
                    yaml.safe_dump(data), encoding="utf-8"
                )
        # Keep the existing run metadata groups when reading the consolidated locks.
        lock_data = {"core": {"repositories": locked_repositories(root, "robot-interface")}}
        settings = scenario.settings
        uses_graph = scenario.graph is not None or settings.visualization == "rviz"
        uses_visualization = settings.visualization == "rviz" or settings.simulator == "physics"
        if uses_graph or uses_visualization:
            visualization = locked_repositories(root, "scene-graph")
            graph = {name: visualization.pop(name) for name in ("hydra", "spark_dsg")}
            if uses_graph:
                lock_data["graph"] = {"repositories": graph}
            if uses_visualization:
                lock_data["visualization"] = {"repositories": visualization}
        if scenario.goal is not None or chat:
            planner = locked_repositories(root, "planning")
            lock_data["heracles"] = {"repositories": {"heracles": planner.pop("heracles")}}
            lock_data["planner"] = {"repositories": planner}
        self.metadata = {
            "command": sys.argv, **asdict(settings), "pddl_goal": scenario.goal,
            "graph_source": "heracles" if scenario.goal is not None or chat else None,
            "source_graph": {"path": str(scenario.graph_path), "sha256": scenario.graph_checksum},
            "upstream_versions": lock_data,
            "backend": "gazebo_harmonic" if settings.simulator == "physics" else "minimalist",
            "seed": scenario.data["seed"], "ros_distro": os.getenv("ROS_DISTRO"),
        }
        self.update_metadata()
        self.trace = (self.directory / "robot_poses.csv").open("w", newline="", encoding="utf-8")
        self.writer = csv.writer(self.trace)
        self.writer.writerow(("tick", "elapsed_s", "x", "y", "yaw"))

    def update_metadata(self, **fields):
        self.metadata.update(fields)
        pending = self.directory / ".run_metadata.tmp"
        try:
            write_json(pending, self.metadata)
            pending.replace(self.directory / "run_metadata.json")
        finally:
            pending.unlink(missing_ok=True)

    def resolved_plan(self, plan):
        self.plan = plan
        self.compiled_plans.append(asdict(plan))
        single = self.directory / "compiled_plan.json"
        if len(self.compiled_plans) == 1:
            write_json(single, self.compiled_plans[0])
        else:
            write_jsonl(self.directory / "compiled_plans.jsonl", self.compiled_plans)
            single.unlink(missing_ok=True)

    def record_planning(self, plan_id, status, total, solver):
        self.planning.append({
            "attempt": len(self.planning) + 1, "status": status, "plan_id": plan_id or None,
            "total_plan_s": round(total, 6), "pddl_solver_s": solver,
        })
        write_jsonl(self.directory / "planning_timings.jsonl", self.planning)

    def pose(self, sim: Simulation) -> None:
        self.writer.writerow((sim.tick, round(sim.tick * STEP, 9), *sim.point, sim.yaw))

    def close(self, sim: Simulation, outcome: dict) -> None:
        self.trace.close()
        if sim.world_events:
            write_jsonl(self.directory / "world_events.jsonl", sim.world_events)
        if self.scratch is not None:
            write_jsonl(self.scratch / "plan_events.jsonl", sim.plan_events)
        write_jsonl(self.directory / "executed_actions.jsonl", map(asdict, sim.results))
        counts = Counter(result.status for result in sim.results)
        robot = sim.world.robot
        actions = self.plan.actions if self.plan is not None else ()
        goal = next((action.points[-1] for action in reversed(actions) if action.points), None)
        if any(action.kind != "FOLLOW" for action in actions) or any(
            result.action_type != "FOLLOW" for result in sim.results
        ):
            write_json(self.directory / "task_state.json", {
                "objects": sim.objects, "held_object": sim.held_object, "inspected": sorted(sim.inspected),
            })
        write_json(self.directory / "metrics.json", {
            "scenario_outcome": outcome["scenario_outcome"],
            "reason": outcome["reason"],
            "mission_completion_success": outcome["mission_completion_success"],
            "action_result_counts": {key: counts[key] for key in ("SUCCESS", "FAILED", "PREEMPTED")},
            "distance_traveled_m": sim.distance,
            "simulated_elapsed_s": round(sim.tick * STEP, 9),
            "runtime_elapsed_s": time.monotonic() - self.started,
            "start_position_error_m": self.start_position_error,
            "goal_position_error_m": dist(sim.point, goal) if goal is not None else None,
            "start_to_end_displacement_m": dist(robot.initial, sim.point),
            "waypoint_tolerance_m": getattr(sim, "planar_tolerance", robot.tolerance),
            "collision_attempts_prevented": sim.prevented,
            "invalid_plan_attempts": sim.invalid,
            "plan_count": len(sim.seen),
            "disturbance_to_stop_s": (
                round((sim.stopped_tick - sim.disturbance_tick) * STEP, 9)
                if sim.disturbance_tick is not None else None
            ),
        })
        write_json(self.directory / "result.json", outcome)
