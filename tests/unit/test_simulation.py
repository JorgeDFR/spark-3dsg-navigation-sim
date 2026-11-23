import csv
import json
from dataclasses import replace
from math import dist, pi
from pathlib import Path

import pytest

from spark_navigation_sim.domain.motion import STEP, Action, Plan, Simulation, normalize
from spark_navigation_sim.domain.world import Event
from spark_navigation_sim.io.results import RunRecorder
from spark_navigation_sim.io.scenario_schema import InputError, load_scenario, load_world

ROOT = Path(__file__).resolve().parents[2]


def scenario(name="static_follow"):
    return load_scenario(ROOT / "scenarios" / f"{name}.yaml")


def execute(config):
    sim = Simulation(config.world, config.events)
    sim.submit(config.plan)
    trace = [(sim.point, sim.yaw)]
    for _ in range(config.max_ticks):
        if sim.active is None:
            break
        sim.step()
        trace.append((sim.point, sim.yaw))
    assert sim.active is None
    return sim, trace


def test_two_segment_path_is_bounded_and_complete():
    sim, trace = execute(scenario())
    assert sim.distance == pytest.approx(2.0)
    assert sim.point == (1.0, 1.0)
    assert sim.results[0].reached == ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0))
    assert sim.results[0].status == "SUCCESS"
    for (previous, old_yaw), (point, yaw) in zip(trace, trace[1:]):
        assert dist(previous, point) <= 0.5 * STEP + 1e-9
        assert abs(normalize(yaw - old_yaw)) <= 1.0 * STEP + 1e-9
        assert -pi <= yaw < pi
    assert normalize(5 * pi) == -pi


def test_block_is_deterministic_and_stops_before_increment():
    sim, trace = execute(scenario("blocked_route"))
    repeat, repeated_trace = execute(scenario("blocked_route"))
    assert trace == repeated_trace
    assert sim.world_events == repeat.world_events == [
        {"tick": 45, "type": "block_edge", "edge": ("b", "c"), "old": False, "new": True}
    ]
    assert 0 < sim.point[1] < 1
    assert trace[-1] == trace[-2]
    assert sim.prevented == 1
    assert sim.disturbance_tick == sim.stopped_tick == 45
    assert sim.results[0].detail == "blocked_path"


def test_events_at_same_tick_follow_input_order():
    config = scenario()
    events = (Event(45, "block_edge", ("b", "c")), Event(45, "unblock_edge", ("b", "c")))
    sim, _ = execute(replace(config, events=events))
    assert [(row["old"], row["new"]) for row in sim.world_events] == [(False, True), (True, False)]
    assert sim.results[0].status == "SUCCESS"


def test_preemption_retires_pending_actions_and_duplicate_ids():
    config = scenario()
    sim = Simulation(config.world)
    original = replace(config.plan, actions=config.plan.actions * 2)
    sim.submit(original)
    for _ in range(5):
        sim.step()
    sim.submit(original)
    sim.submit(replace(original, plan_id="foreign", robot="other"))
    assert sim.active == original
    assert not sim.results
    replacement = Plan("return", "hilbert", (Action("FOLLOW", ((0.0, 0.0),)),))
    sim.submit(replacement)
    sim.submit(original)
    while sim.active:
        sim.step()
    sim.submit(replacement)
    assert [(r.plan_id, r.action_index, r.status) for r in sim.results] == [
        (original.plan_id, 0, "PREEMPTED"), (original.plan_id, 1, "PREEMPTED"),
        ("return", 0, "SUCCESS"),
    ]
    assert len(sim.seen) == 2


@pytest.mark.parametrize(("action", "reason"), [
    (Action("FOLLOW", ((1.0, 1.0),)), "non_traversable_path"),
    (Action("FOLLOW", ((0.0, 0.0), (1.0, 0.0), (1.2, 1.0))), "non_traversable_path"),
    (Action("FOLLOW", ((float("nan"), 0.0),)), "non_finite_path"),
    (Action("FOLLOW"), "empty_path"),
    (Action("FOLLOW", invalid="invalid_frame"), "invalid_frame"),
    (Action("PICK"), "unsupported_action"),
])
def test_rejects_invalid_action_before_moving(action, reason):
    config = scenario()
    follow = config.plan.actions[0]
    plan = replace(config.plan, actions=(action, follow))
    sim, _ = execute(replace(config, plan=plan))
    assert sim.distance == 0
    assert [(r.status, r.detail) for r in sim.results] == [
        ("FAILED", reason), ("PREEMPTED", "prior_action_failed"),
    ]


def test_successful_multi_action_plan_keeps_indices():
    config = scenario()
    out = Action("FOLLOW", ((1.0, 0.0),))
    back = Action("FOLLOW", ((0.0, 0.0),))
    plan = replace(config.plan, actions=(out, back))
    sim, _ = execute(replace(config, plan=plan))
    assert sim.point == config.world.robot.initial
    assert [(r.action_index, r.status) for r in sim.results] == [(0, "SUCCESS"), (1, "SUCCESS")]


@pytest.mark.parametrize(("edit", "error"), [
    (lambda cfg: cfg.update(frame_id="map"), "frame_id"),
    (lambda cfg: cfg["robot"]["initial_pose"].update(x=2), "initial pose"),
    (lambda cfg: cfg["navigation"].update(certified_clearance_radius_m=0.1), "footprint"),
    (lambda cfg: cfg["navigation"]["edges"].append(["a", "unknown"]), "invalid edge"),
    (lambda cfg: cfg["navigation"]["edges"].extend([["a", "c"], ["b", "d"]]), "crosses"),
    (lambda cfg: cfg["robot"].update(max_linear_speed_mps=True), "finite number"),
])
def test_bad_world_reports_reason(edit, error):
    data = scenario().world_data
    edit(data)
    with pytest.raises(InputError, match=error):
        load_world(data)


def test_recorded_expected_failure_remains_a_failed_mission(tmp_path):
    config = scenario("blocked_route")
    sim = Simulation(config.world, config.events)
    recorder = RunRecorder(tmp_path, ROOT, config)
    recorder.pose(sim)
    sim.submit(config.plan)
    for _ in range(config.max_ticks):
        if sim.active is None:
            break
        sim.step()
        recorder.pose(sim)
    outcome = {
        "scenario_outcome": "PASS",
        "mission_completion_success": False,
        "terminal_status": "FAILED",
        "reason": "blocked_path",
    }
    recorder.close(sim, outcome)
    saved = json.loads((recorder.directory / "result.json").read_text())
    metrics = json.loads((recorder.directory / "metrics.json").read_text())
    assert saved == outcome
    assert metrics["mission_completion_success"] is False
    assert metrics["action_result_counts"] == {"SUCCESS": 0, "FAILED": 1, "PREEMPTED": 0}
    assert metrics["disturbance_to_stop_s"] == 0
    with (recorder.directory / "robot_poses.csv").open() as stream:
        assert len(list(csv.DictReader(stream))) == sim.tick + 1
