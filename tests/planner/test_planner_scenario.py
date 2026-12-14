"""Exercise the locked planner through the public scenario entry point."""

import json
import subprocess
from itertools import pairwise
from math import dist
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
OFFICE_CHAIR = "o165"


LOOP_POINTS = ((0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0))
LOOP_EDGES = ((0, 1), (1, 2), (2, 3), (3, 0))


def make_fixture(path: Path, positions=LOOP_POINTS, edges=LOOP_EDGES, object_point=None) -> None:
    import spark_dsg

    graph = spark_dsg.DynamicSceneGraph()
    layer_name = spark_dsg.DsgLayers.MESH_PLACES
    layer_key = spark_dsg.DsgLayers.name_to_layer_id(layer_name)
    graph.add_layer(layer_key.layer, layer_key.partition, layer_name)
    node_ids = []
    for index, (x, y) in enumerate(positions):
        node_id = spark_dsg.NodeSymbol("P", index).value
        attributes = spark_dsg.PlaceNodeAttributes()
        attributes.position = [x, y, 0.0]
        if not graph.add_node(layer_name, node_id, attributes):
            raise RuntimeError(f"cannot add fixture node P{index}")
        node_ids.append(node_id)
    for left, right in edges:
        if not graph.insert_edge(node_ids[left], node_ids[right]):
            raise RuntimeError("cannot add fixture edge")
    if object_point is not None:
        attrs = spark_dsg.ObjectNodeAttributes()
        attrs.position = object_point
        attrs.semantic_label = 1
        assert graph.add_node(spark_dsg.DsgLayers.OBJECTS, spark_dsg.NodeSymbol("O", 1).value, attrs)
        graph.set_labelspace(spark_dsg.Labelspace({1: "parcel"}), "OBJECTS")
    graph.save(str(path), False)


def test_pddl_scenario_uses_the_overridden_robot_start(tmp_path):
    dsg = tmp_path / "fixture.dsg.json"
    make_fixture(dsg)
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text(yaml.safe_dump({
        "schema_version": 1,
        "scenario_id": "planner_test",
        "world": str(ROOT / "tests/fixtures/worlds/office_loop.yaml"),
        "dsg": dsg.name,
        "pddl_goal": "(and (visited-place p2) (at-place p1))",
        "initial_state": {"robot_pose": {"x": 0, "y": 1, "yaw": 0}},
        "max_duration_s": 12,
    }))
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", str(scenario), "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=135,
    )
    directory, = (tmp_path / "runs").iterdir()
    assert process.returncode == 0, process.stdout + process.stderr + f"\nRun artifacts: {directory}"
    result = json.loads((directory / "result.json").read_text())
    assert result["mission_completion_success"] is True
    plan = json.loads((directory / "compiled_plan.json").read_text())
    follow, = plan["actions"]
    assert follow["kind"] == "FOLLOW"
    assert follow["points"][-2:] == [[1, 1], [1, 0]]
    row, = read_rows(directory, "executed_actions.jsonl")
    assert row["reached"][-2:] == [[1, 1], [1, 0]]
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["distance_traveled_m"] == pytest.approx(2)
    assert metrics["goal_position_error_m"] == 0
    timing = json.loads((directory / "planning_timings.jsonl").read_text())
    assert timing["plan_id"] == plan["plan_id"]
    assert 0 < timing["pddl_solver_s"] <= timing["total_plan_s"]


def test_office_chat_draft_round_trips_rules_and_positions(tmp_path):
    from spark_navigation_sim.io.scenario_draft import ScenarioDraft
    from spark_navigation_sim.io.scenario_schema import load_scenario, resolve_object_interaction_flags

    draft = ScenarioDraft(scenario=ROOT / "scenarios/chat/office.yaml")
    assert draft.chat and draft.clauses is None
    door = next(name for name, label in draft.object_classes.items() if label == "door")
    assert draft.object_flags()[door] == {"suspicious": True, "manipulable": False}
    x, y, z = draft.objects[door]
    draft.set_object_position(door, {"x": x + 0.1, "y": y, "z": z})
    draft.set_interaction_rule("symbol", door, {"suspicious": False})
    draft.data.update(scenario_id="chat_copy", path_follower="bspline", smoothness=0.25)
    path = draft.export(tmp_path)

    reopened = ScenarioDraft(scenario=path)
    assert reopened.chat and reopened.clauses is None
    assert reopened.objects[door] == (x + 0.1, y, z)
    scenario = load_scenario(path, chat=True)
    flags = resolve_object_interaction_flags(reopened.interaction_rules, scenario.graph)
    assert flags[door] == {"suspicious": False, "manipulable": False}
    assert scenario.settings.path_follower == "bspline"
    assert scenario.settings.smoothness == 0.25
    reopened.set_object_position(door, None)
    assert reopened.objects[door] == (x, y, z)


@pytest.mark.parametrize("suspicious", [True, False])
def test_scenario_object_policy_reaches_the_planner(tmp_path, suspicious):
    dsg = tmp_path / "fixture.dsg.json"
    make_fixture(dsg, object_point=(1.0, 0.0, 0.1))
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text(yaml.safe_dump({
        "schema_version": 1,
        "scenario_id": "object_policy",
        "world": str(ROOT / "tests/fixtures/worlds/office_loop.yaml"),
        "dsg": dsg.name,
        "pddl_goal": "(at-place p1)",
        "initial_state": {
            "robot_pose": {"x": 0, "y": 0, "yaw": 0},
            "object_interaction_flags": [
                {"type": "symbol", "match": "o1", "flags": {"suspicious": suspicious}},
                {"type": "label", "match": "parcel", "flags": {"suspicious": True, "manipulable": False}},
            ],
        },
        "max_duration_s": 12,
    }))
    directory = run_office_demo(scenario, tmp_path)
    tasks = [(row["action_type"], row["object_id"]) for row in read_rows(directory, "executed_actions.jsonl")
             if row["action_type"] != "FOLLOW"]
    assert tasks == ([("GAZE", "o1")] if suspicious else [])


def test_scenario_draft_can_reopen_and_edit_a_pddl_scenario(tmp_path):
    from spark_navigation_sim.io.scenario_draft import ScenarioDraft
    from spark_navigation_sim.io.scenario_schema import load_scenario

    source = ROOT / "scenarios/planning/detour_with_swivel_chair.yaml"
    draft = ScenarioDraft(scenario=source)
    original_goal = draft.clauses
    original_events = draft.data["events"]
    draft.data["scenario_id"] = "edited_detour"
    draft.set_clauses([*original_goal, "(not (visited-place p195675))"])
    target = draft.export(tmp_path)
    loaded = load_scenario(target)
    reopened = ScenarioDraft(scenario=target)
    assert reopened.clauses == [*original_goal, "(not (visited-place p195675))"]
    assert loaded.data["events"] == original_events
    assert loaded.data["replanning"]
    assert loaded.graph_path == draft.graph_path
    assert loaded.world.robot.initial == draft.world.robot.initial


def run_office_demo(scenario, output, simulator="minimalist", timeout=135, *, replans=False):
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", str(scenario), "--simulator", simulator,
         "--visualization", "none", "--output", str(output)],
        cwd=ROOT, capture_output=True, text=True, timeout=timeout,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    directory, = (output / "runs").iterdir()
    result = json.loads((directory / "result.json").read_text())
    assert result["mission_completion_success"] is True
    plan_file = "compiled_plans.jsonl" if replans else "compiled_plan.json"
    assert (directory / plan_file).is_file()
    assert not (directory / "resolved_actions.yaml").exists()
    return directory


def read_rows(directory, filename):
    return [json.loads(line) for line in (directory / filename).read_text().splitlines()]


def waypoint_position(directory, name, axes="xy"):
    world = yaml.safe_load((directory / "resolved_world.yaml").read_text())
    point = world["navigation"]["waypoints"][name]
    return [point[axis] for axis in axes]


def assert_office_chair_result(directory, destination):
    state = json.loads((directory / "task_state.json").read_text())
    assert OFFICE_CHAIR in state["inspected"]
    assert state["held_object"] is None
    assert state["objects"][OFFICE_CHAIR] == waypoint_position(directory, destination, "xyz")
    world = yaml.safe_load((ROOT / "data/worlds/office.yaml").read_text())
    other_chair = world["objects"]["o121"]
    assert state["objects"]["o121"] == [other_chair[axis] for axis in "xyz"]


@pytest.mark.parametrize("simulator", ["minimalist", pytest.param("physics", marks=pytest.mark.physics)])
def test_office_planner_reaches_a_nearby_waypoint(tmp_path, simulator):
    directory = run_office_demo("scenarios/planning/reach_nearby_waypoint.yaml", tmp_path, simulator)
    rows = read_rows(directory, "executed_actions.jsonl")
    assert all(row["action_type"] == "FOLLOW" and row["status"] == "SUCCESS" for row in rows)
    reached = [point for row in rows for point in row["reached"]]
    assert sum(start != end for start, end in pairwise(reached)) > 5
    assert reached[-1] == waypoint_position(directory, "P189060")
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["distance_traveled_m"] > 4
    assert metrics["goal_position_error_m"] <= (0.09 if simulator == "physics" else 0)


def test_office_patrol_visits_checkpoint_and_bypasses_excluded_places(tmp_path):
    directory = run_office_demo("scenarios/planning/patrol_north_to_south.yaml", tmp_path, timeout=270)
    rows = read_rows(directory, "executed_actions.jsonl")
    assert all(row["action_type"] in {"FOLLOW", "GAZE"} and row["status"] == "SUCCESS" for row in rows)
    follows = [row for row in rows if row["action_type"] == "FOLLOW"]
    reached = {tuple(point) for row in follows for point in row["reached"]}
    assert tuple(waypoint_position(directory, "P88830")) in reached
    assert tuple(waypoint_position(directory, "P49951")) not in reached
    assert follows[-1]["reached"][-1] == waypoint_position(directory, "P117398")
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["distance_traveled_m"] > 35


def test_office_planner_inspects_workstation(tmp_path):
    directory = run_office_demo("scenarios/planning/inspect_workstation.yaml", tmp_path)
    rows = read_rows(directory, "executed_actions.jsonl")
    assert all(row["status"] == "SUCCESS" for row in rows)
    assert rows[0]["action_type"] == "FOLLOW"
    gaze, = (row for row in rows if row["action_type"] != "FOLLOW")
    assert (gaze["action_type"], gaze["object_id"]) == ("GAZE", "o383")
    state = json.loads((directory / "task_state.json").read_text())
    assert state["inspected"] == ["o383"]


@pytest.mark.parametrize("scenario_name", ["relocate_swivel_chair", "relocate_swivel_chair_shifted"])
def test_office_planner_relocates_swivel_chair(tmp_path, scenario_name):
    directory = run_office_demo(f"scenarios/planning/{scenario_name}.yaml", tmp_path)
    rows = read_rows(directory, "executed_actions.jsonl")
    assert {row["action_type"] for row in rows} == {"FOLLOW", "GAZE", "PICK", "PLACE"}
    assert all(row["status"] == "SUCCESS" for row in rows)
    assert [(row["action_type"], row["object_id"]) for row in rows if row["action_type"] in {"PICK", "PLACE"}] == [
        ("PICK", OFFICE_CHAIR), ("PLACE", OFFICE_CHAIR),
    ]
    plan = json.loads((directory / "compiled_plan.json").read_text())
    pickup, = (action for action in plan["actions"] if action["kind"] == "PICK")
    world = yaml.safe_load((directory / "resolved_world.yaml").read_text())
    expected_pick = world["objects"][OFFICE_CHAIR]
    assert pickup["target"] == pytest.approx([expected_pick[axis] for axis in "xyz"])
    assert pickup["robot_point"][:2] != pickup["target"][:2]
    place, = (action for action in plan["actions"] if action["kind"] == "PLACE")
    assert place["robot_point"][:2] != place["target"][:2]
    assert_office_chair_result(directory, "P68900")


def test_office_planner_delivers_box_and_keeps_source_waypoint_clear(tmp_path):
    directory = run_office_demo("scenarios/planning/deliver_supply_box.yaml", tmp_path, timeout=195)
    rows = read_rows(directory, "executed_actions.jsonl")
    assert all(row["status"] == "SUCCESS" for row in rows)
    assert [(row["action_type"], row["object_id"]) for row in rows if row["action_type"] != "FOLLOW"] == [
        ("GAZE", "o372"), ("PICK", "o372"), ("PLACE", "o372"),
    ]
    follows = [row for row in rows if row["action_type"] == "FOLLOW"]
    excluded = waypoint_position(directory, "P194617")
    assert all(excluded not in row["reached"] for row in follows)
    assert follows[-1]["reached"][-1] == waypoint_position(directory, "P206453")
    state = json.loads((directory / "task_state.json").read_text())
    assert state["inspected"] == ["o372"]
    assert state["held_object"] is None
    assert state["objects"]["o372"] == waypoint_position(directory, "P206450", "xyz")


@pytest.mark.parametrize("mode", ["unchanged", "write_back"])
def test_office_planner_detours_without_picking_up_the_chair_again(tmp_path, mode):
    source = ROOT / "scenarios/planning/detour_with_swivel_chair.yaml"
    scenario = yaml.safe_load(source.read_text())
    for key in ("world", "dsg"):
        scenario[key] = str((source.parent / scenario[key]).resolve())
    scenario["manipulation_graph"] = mode
    path = tmp_path / source.name
    path.write_text(yaml.safe_dump(scenario))
    directory = run_office_demo(path, tmp_path, timeout=240, replans=True)
    assert json.loads((directory / "run_metadata.json").read_text())["manipulation_graph"] == mode
    first, replacement = read_rows(directory, "compiled_plans.jsonl")
    assert not (directory / "compiled_plan.json").exists()
    assert first["plan_id"] != replacement["plan_id"]
    rows = read_rows(directory, "executed_actions.jsonl")
    first_rows = [row for row in rows if row["plan_id"] == first["plan_id"]]
    assert first_rows[0]["action_type"] == "FOLLOW" and first_rows[0]["status"] == "SUCCESS"
    assert [(row["action_type"], row["object_id"]) for row in first_rows
            if row["status"] == "SUCCESS" and row["action_type"] != "FOLLOW"] == [
        ("GAZE", OFFICE_CHAIR), ("PICK", OFFICE_CHAIR),
    ]
    blocked, = (row for row in first_rows if row["status"] == "FAILED")
    assert (blocked["action_type"], blocked["detail"]) == ("FOLLOW", "blocked_path")
    repaired_rows = [row for row in rows if row["plan_id"] == replacement["plan_id"]]
    assert all(row["status"] == "SUCCESS" for row in repaired_rows)
    assert [(row["action_type"], row["object_id"]) for row in repaired_rows if row["action_type"] != "FOLLOW"] == [
        ("PLACE", OFFICE_CHAIR),
    ]
    event, = read_rows(directory, "world_events.jsonl")
    assert (event["type"], event["obstacle_id"]) == ("add_obstacle", "aisle_barrier")
    assert len(event["blocked_edges"]) > 1
    closed_edges = {
        frozenset(tuple(waypoint_position(directory, name)) for name in edge)
        for edge in event["blocked_edges"]
    }
    reached = [tuple(point) for row in repaired_rows for point in row["reached"]]
    traversed = [frozenset((start, end)) for start, end in pairwise(reached) if start != end]
    assert len(traversed) > 5
    assert not closed_edges.intersection(traversed)
    assert_office_chair_result(directory, "P78989")


def obstacle_event(name, x, y):
    return {"tick": 1, "type": "add_obstacle", "obstacle_id": name,
            "center": {"x": x, "y": y, "z": 0.25},
            "size": {"x": 0.1, "y": 0.1, "z": 0.5}, "expansion_m": 0}


@pytest.mark.parametrize("detour", [True, False])
def test_replanning_after_route_closure(tmp_path, detour):
    dsg = tmp_path / "fixture.dsg.json"
    make_fixture(dsg)
    scenario = tmp_path / "scenario.yaml"
    events = [obstacle_event("direct", 0.5, 0)]
    if not detour:
        events.append(obstacle_event("alternate", 0, 0.5))
    data = {
        "schema_version": 1,
        "scenario_id": "planner_repair",
        "world": str(ROOT / "tests/fixtures/worlds/office_loop.yaml"),
        "dsg": dsg.name,
        "pddl_goal": "(at-place p1)",
        "replanning": True,
        "events": events,
        "initial_state": {"robot_pose": {"x": 0, "y": 0, "yaw": 0}},
        "max_duration_s": 25,
    }
    if not detour:
        data["expected"] = {"terminal_status": "FAILED", "reason": "unsolvable"}
    scenario.write_text(yaml.safe_dump(data))
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", str(scenario), "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=240,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    directory, = (tmp_path / "runs").iterdir()
    result = json.loads((directory / "result.json").read_text())
    assert result["mission_completion_success"] is detour
    if detour:
        plans = read_rows(directory, "compiled_plans.jsonl")
        assert len(plans) == 2
    else:
        assert (directory / "compiled_plan.json").is_file()
        assert not (directory / "compiled_plans.jsonl").exists()
    timings = [json.loads(line) for line in (directory / "planning_timings.jsonl").read_text().splitlines()]
    assert [row["status"] for row in timings] == ["planned", "planned" if detour else "unsolvable"]
    assert all(0 < row["pddl_solver_s"] <= row["total_plan_s"] for row in timings)
    if detour:
        assert plans[0]["plan_id"] != plans[1]["plan_id"]
        points = [point for action in plans[1]["actions"] for point in action["points"]]
        assert [0, 1] in points and [1, 1] in points and points[-1] == [1, 0]


def test_replanning_continues_while_holding(tmp_path):
    import spark_dsg

    dsg = tmp_path / "holding.dsg.json"
    positions = ((0., 0.), (.5, 0.), (1.05, 0.), (1.55, 0.), (0., .5), (1.05, .5))
    edges = ((0, 1), (1, 2), (2, 3), (0, 4), (4, 5), (5, 2))
    object_point = (.27, 0., .1)
    make_fixture(dsg, positions, edges, object_point)

    world = yaml.safe_load((ROOT / "tests/fixtures/worlds/office_loop.yaml").read_text())
    world["navigation"]["waypoints"] = {
        f"p{index}": {"x": x, "y": y, "dsg_node": str(spark_dsg.NodeSymbol("P", index).value)}
        for index, (x, y) in enumerate(positions)
    }
    world["navigation"]["edges"] = [[f"p{left}", f"p{right}"] for left, right in edges]
    world["objects"] = {"o1": dict(zip(("x", "y", "z"), object_point))}
    world_path = tmp_path / "holding.world.yaml"
    world_path.write_text(yaml.safe_dump(world))
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text(yaml.safe_dump({
        "schema_version": 1,
        "scenario_id": "planner_repair_holding",
        "world": world_path.name,
        "dsg": dsg.name,
        "pddl_goal": "(object-in-place o1 p3)",
        "replanning": True,
        "events": [obstacle_event("direct", 0.25, 0)],
        "initial_state": {"robot_pose": {"x": 0, "y": 0, "yaw": 0}},
        "max_duration_s": 30,
    }))
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", str(scenario), "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=240,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    directory, = (tmp_path / "runs").iterdir()
    first, replacement = [
        json.loads(line) for line in (directory / "compiled_plans.jsonl").read_text().splitlines()
    ]
    assert first["actions"][0]["kind"] == "PICK"
    assert all(action["kind"] != "PICK" for action in replacement["actions"])
    assert replacement["actions"][-1]["kind"] == "PLACE"
    state = json.loads((directory / "task_state.json").read_text())
    assert state["held_object"] is None
    assert state["objects"]["o1"] == [1.55, 0., 0.]


def test_chat_highlights_an_object_from_a_fresh_graph_snapshot(monkeypatch):
    from types import SimpleNamespace

    import spark_dsg

    from spark_navigation_sim.ros.chat_runner import ChatSession

    graph = spark_dsg.DynamicSceneGraph()
    attrs = spark_dsg.ObjectNodeAttributes()
    attrs.bounding_box = spark_dsg.BoundingBox([2.0, 4.0, 6.0], [1.0, 2.0, 3.0])
    assert graph.add_node("OBJECTS", spark_dsg.NodeSymbol("O", 383).value, attrs)
    snapshot = graph.to_binary(False)
    highlights = []
    robot = SimpleNamespace(action_display=SimpleNamespace(highlight=highlights.append))
    session = ChatSession(None, robot, None, None, None, None, None, None)
    monkeypatch.setattr(session, "graph", lambda: spark_dsg.DynamicSceneGraph.from_binary(snapshot))

    reply = session.handle({"operation": "highlight", "symbols": ["O383"]}, planner=None)

    assert reply == {"message": "Highlighted o383"}
    segments = highlights[0]["o383"]
    assert len(segments) == 24
    assert segments[:2] == [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
    assert len(set(segments)) == 8


@pytest.mark.parametrize("simulator", ["minimalist", pytest.param("physics", marks=pytest.mark.physics)])
def test_chat_executes_only_approved_plans_across_turns(tmp_path, simulator):
    import sys
    from types import SimpleNamespace

    from spark_navigation_sim.io.scenario_schema import load_scenario
    from spark_navigation_sim.ros.chat_runner import run

    dsg = tmp_path / "fixture.dsg.json"
    make_fixture(dsg)
    path = tmp_path / "scene.yaml"
    path.write_text(yaml.safe_dump({
        "schema_version": 1,
        "scenario_id": "chat_test",
        "world": str(ROOT / "tests/fixtures/worlds/office_loop.yaml"),
        "dsg": dsg.name,
        "initial_state": {"robot_pose": {"x": 0, "y": 1, "yaw": 0}},
        "max_duration_s": 30,
    }))
    client = tmp_path / "client.py"
    client.write_text("""
import json
import socket
import sys

with socket.socket(fileno=int(sys.argv[-1])) as client, client.makefile("rwb") as stream:
    def ask(operation, **fields):
        stream.write(json.dumps(dict(operation=operation, **fields)).encode() + b"\\n")
        stream.flush()
        return json.loads(stream.readline())

    candidate = ask("propose", goal="(at-place p0)")["plan_id"]
    assert "already awaiting" in ask("propose", goal="(at-place p2)")["message"]
    assert "no longer" in ask("accept", plan_id="stale")["message"]
    assert "rejected" in ask("reject", plan_id=candidate)["message"]
    candidate = ask("propose", goal="(and (visited-place p2) (at-place p1))")
    assert candidate["preview"].count("Navigate") == 1
    reply = ask("accept", plan_id=candidate["plan_id"])
    assert "SUCCESS" in reply["message"], reply
    if sys.argv[1] == "minimalist":
        # Gazebo can finish within tolerance without being exactly on the graph node.
        reply = ask("propose", goal="(at-place p1)")
        assert "already satisfied" in reply["message"], reply
    candidate = ask("propose", goal="(at-place p0)")["plan_id"]
    reply = ask("accept", plan_id=candidate)
    assert "SUCCESS" in reply["message"], reply
""")
    scene = load_scenario(path, visualization="none", simulator=simulator, chat=True)
    run(scene, SimpleNamespace(output=tmp_path), [sys.executable, str(client), simulator], {})
    directory, = (tmp_path / "runs").iterdir()
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["plan_count"] == 2
    plans = read_rows(directory, "compiled_plans.jsonl")
    assert [plan["actions"][-1]["points"][-1] for plan in plans] == [[1, 0], [0, 0]]
    assert plans[0]["actions"][0]["points"][-2:] == [[1, 1], [1, 0]]
    rows = read_rows(directory, "executed_actions.jsonl")
    assert {row["plan_id"] for row in rows} == {plan["plan_id"] for plan in plans}
    assert all(row["status"] == "SUCCESS" for row in rows)
    if simulator == "physics":
        feedback = json.loads((directory / "gazebo" / "feedback.json").read_text())
        assert feedback["odom_samples"] > 10
        second_start = plans[1]["actions"][0]["points"][0]
        assert dist(second_start, LOOP_POINTS[1]) <= metrics["waypoint_tolerance_m"]
        assert metrics["goal_position_error_m"] <= metrics["waypoint_tolerance_m"]
    else:
        assert metrics["distance_traveled_m"] == pytest.approx(3)
