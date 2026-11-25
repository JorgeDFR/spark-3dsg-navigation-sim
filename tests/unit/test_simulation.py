import csv
import json
from dataclasses import replace
from math import atan2, ceil, dist, pi
from pathlib import Path

import pytest

from spark_navigation_sim.domain.motion import STEP, Action, Plan, Simulation, normalize
from spark_navigation_sim.domain.world import Event
from spark_navigation_sim.io.results import RunRecorder
from spark_navigation_sim.io.scenario_schema import InputError, load_events, load_scenario, load_world

ROOT = Path(__file__).resolve().parents[2]


def scenario(name="static_follow"):
    return load_scenario(ROOT / "tests/fixtures/scenarios" / f"{name}.yaml")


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


def test_expanded_obstacle_blocks_multiple_edges_and_stops_motion():
    config = scenario()
    events = load_events([{
        "tick": 1, "type": "add_obstacle", "obstacle_id": "barrier",
        "center": {"x": 0.78, "y": 0.38, "z": 0.25},
        "size": {"x": 0.1, "y": 0.1, "z": 0.5}, "expansion_m": 0.05,
    }], config.world, config.max_ticks)
    sim, _ = execute(replace(config, events=events))
    assert sim.results[0].detail == "blocked_path"
    assert sim.distance == 0
    assert sim.disturbance_tick == sim.stopped_tick == 1
    assert sim.world.blocked == {("a", "b"), ("b", "c")}
    assert sim.world_events[0]["blocked_edges"] == [("a", "b"), ("b", "c")]
    assert set(sim.world.obstacles) == {"barrier"}
    assert not config.world.obstacles and not config.world.blocked


def test_removing_obstacles_respects_overlapping_boxes_and_explicit_closures():
    config = scenario()
    box = {"type": "add_obstacle", "center": {"x": 0.5, "y": 0.5, "z": 0.25},
           "size": {"x": 0.45, "y": 0.45, "z": 0.5}}
    events = load_events([
        {"tick": 1, **box, "obstacle_id": "first"},
        {"tick": 1, **box, "obstacle_id": "second"},
        {"tick": 1, "type": "block_edge", "edge": ["a", "b"]},
        {"tick": 1, "type": "remove_obstacle", "obstacle_id": "first"},
        {"tick": 1, "type": "remove_obstacle", "obstacle_id": "second"},
    ], config.world, config.max_ticks)
    sim, _ = execute(replace(config, events=events))
    assert not sim.world.obstacles
    assert sim.world_events[3]["reopened_edges"] == []
    assert sim.world_events[4]["reopened_edges"] == [("a", "d"), ("b", "c"), ("c", "d")]
    assert sim.world.blocked == {("a", "b")}
    assert sim.edge_blocked_at == {("a", "b"): 1}


def test_obstacle_intersection_uses_waypoint_elevation():
    world = scenario().world
    events = load_events([{
        "tick": 1, "type": "add_obstacle", "obstacle_id": "barrier",
        "center": {"x": 0.5, "y": 0.0, "z": 1.0},
        "size": {"x": 0.1, "y": 0.1, "z": 0.5},
    }], world, 1)
    assert world.obstacle_edges(events[0].obstacle) == set()
    world.elevations.update(a=0.0, b=2.0)
    assert world.apply(events[0])["blocked_edges"] == [("a", "b")]


@pytest.mark.parametrize(("edit", "message"), [
    (lambda box: box["size"].update(x=0), "size must be positive"),
    (lambda box: box.update(expansion_m=-1), "must be non-negative"),
    (lambda box: box["center"].update(z=float("inf")), "finite number"),
    (lambda box: box.update(type="remove_obstacle"), "unexpected fields"),
])
def test_rejects_invalid_obstacle_events(edit, message):
    config = scenario()
    box = {"tick": 1, "type": "add_obstacle", "obstacle_id": "barrier",
           "center": {"x": 0, "y": 0, "z": 0}, "size": {"x": 1, "y": 1, "z": 1}}
    edit(box)
    with pytest.raises(InputError, match=message):
        load_events([box], config.world, config.max_ticks)


def test_new_attempt_restores_state_from_the_same_scenario():
    config = scenario("inspect_and_move")
    edge = config.world.edges[0]
    sim, _ = execute(config)
    sim.world.apply(Event(1, "block_edge", edge))
    retry = Simulation(config.world, config.events)
    assert (retry.tick, retry.point, retry.yaw) == (0, config.world.robot.initial, config.world.robot.yaw)
    assert retry.objects == config.world.objects
    assert retry.objects != sim.objects
    assert not retry.world.blocked and not retry.inspected
    assert retry.held_object is None and not retry.results
    retry.submit(config.plan)
    assert retry.active == config.plan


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
    (Action("WAIT"), "unsupported_action"),
    (Action("PICK"), "invalid_target"),
    (Action("PLACE", object_id="parcel", robot_point=(0, 0, 0), target=(0, 0, 0)), "object_not_held"),
    (Action("PICK", object_id="parcel", robot_point=(0, 0, 0), target=(0, 0, 0)), "unknown_object"),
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


def test_inspect_pick_follow_and_place_updates_only_simulated_state(tmp_path):
    config = scenario("inspect_and_move")
    sim = Simulation(config.world, config.events)
    sim.submit(config.plan)
    gaze, _, _, place = config.plan.actions
    heading = atan2(gaze.target[1], gaze.target[0])
    turn_ticks = ceil(heading / (config.world.robot.angular_speed * STEP))
    for _ in range(turn_ticks + 9):
        sim.step()
        assert not sim.results and not sim.inspected
    assert sim.yaw == pytest.approx(heading)
    sim.step()
    assert sim.inspected == {"parcel"}

    for _ in range(19):
        sim.step()
        assert sim.held_object is None and sim.objects == config.world.objects
    sim.step()
    assert sim.held_object == "parcel" and not sim.objects

    while sim.index == 2 and sim.tick < config.max_ticks:
        sim.step()
    assert sim.index == 3
    for _ in range(19):
        sim.step()
        assert sim.held_object == "parcel" and not sim.objects
    sim.step()
    assert sim.active is None
    assert [(result.action_type, result.status, result.detail) for result in sim.results] == [
        ("GAZE", "SUCCESS", "inspection_completed"),
        ("PICK", "SUCCESS", "object_picked"),
        ("FOLLOW", "SUCCESS", "waypoints_reached"),
        ("PLACE", "SUCCESS", "object_placed"),
    ]
    assert sim.inspected == {"parcel"}
    assert sim.held_object is None
    assert sim.objects == {"parcel": place.target}
    assert config.world.objects == {"parcel": (0.25, 0.35, 0.15)}
    recorder = RunRecorder(tmp_path, ROOT, config)
    recorder.close(sim, {"scenario_outcome": "PASS", "reason": "object_placed", "mission_completion_success": True})
    assert json.loads((recorder.directory / "task_state.json").read_text())["objects"] == {
        "parcel": [1.25, 0.35, 0.15],
    }
    assert json.loads((recorder.directory / "metrics.json").read_text())["goal_position_error_m"] == 0


def test_replacing_a_pending_pick_starts_a_fresh_duration():
    config = scenario("inspect_and_move")
    sim = Simulation(config.world)
    pick = replace(config.plan, actions=(config.plan.actions[1],))
    sim.submit(pick)
    for _ in range(19):
        sim.step()
    sim.submit(replace(pick, plan_id="replacement"))
    assert sim.results[0].status == "PREEMPTED"
    for _ in range(19):
        sim.step()
        assert sim.held_object is None and sim.objects == config.world.objects
    sim.step()
    assert sim.held_object == "parcel"
    assert sim.results[-1].status == "SUCCESS"
