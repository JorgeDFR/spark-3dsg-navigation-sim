"""Exercise the locked planner through the public scenario entry point."""

import json
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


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
    assert all(action["kind"] == "FOLLOW" for action in plan["actions"])
    assert plan["actions"][0]["points"][-1] == [1, 1]
    assert plan["actions"][-1]["points"][-1] == [1, 0]
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["distance_traveled_m"] == pytest.approx(2)
    assert metrics["goal_position_error_m"] == 0
    timing = json.loads((directory / "planning_timings.jsonl").read_text())
    assert timing["plan_id"] == plan["plan_id"]
    assert 0 < timing["pddl_solver_s"] <= timing["total_plan_s"]


@pytest.mark.parametrize("simulator", ["minimalist", pytest.param("physics", marks=pytest.mark.physics)])
@pytest.mark.parametrize(("name", "checkpoints", "finish", "inspected"), [
    ("office_eastbound_checkpoints", ("P65233", "P65230"), "P65229", []),
    ("office_corner_survey", ("P194613", "P194615"), "P195521", ["o383"]),
    ("courtyard_diagonal_sweep", ("P83730", "P83729"), "P5951", []),
])
def test_pddl_scenario_visits_checkpoints_and_finishes(name, checkpoints, finish, inspected, simulator, tmp_path):
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", f"scenarios/planning/{name}.yaml", "--simulator", simulator,
         "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=550,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    directory, = (tmp_path / "runs").iterdir()
    result = json.loads((directory / "result.json").read_text())
    assert result["mission_completion_success"]
    assert (directory / "compiled_plan.json").is_file()
    assert not (directory / "resolved_actions.yaml").exists()
    world = yaml.safe_load((directory / "resolved_world.yaml").read_text())
    waypoints = world["navigation"]["waypoints"]
    expected = {name: (waypoints[name]["x"], waypoints[name]["y"]) for name in (*checkpoints, finish)}
    rows = [json.loads(line) for line in (directory / "executed_actions.jsonl").read_text().splitlines()]
    assert all(row["status"] == "SUCCESS" for row in rows)
    assert [row["action_type"] for row in rows if row["action_type"] != "FOLLOW"] == ["GAZE"] * len(inspected)
    assert [row["object_id"] for row in rows if row["action_type"] == "GAZE"] == inspected
    follows = [row for row in rows if row["action_type"] == "FOLLOW"]
    assert len(follows) >= 3
    reached = {tuple(point) for row in follows for point in row["reached"]}
    assert reached.issuperset(expected[name] for name in checkpoints)
    assert tuple(rows[-1]["reached"][-1]) == expected[finish]
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["goal_position_error_m"] <= (0.09 if simulator == "physics" else 0)


@pytest.mark.parametrize("pickup_xyz", [None, [-5.495691251754761, 38.201327896118165, 1.4]])
def test_office_pddl_scenario_inspects_and_relocates(tmp_path, pickup_xyz):
    source = ROOT / "scenarios/planning/office_test.yaml"
    scenario = yaml.safe_load(source.read_text())
    for key in ("dsg", "world"):
        scenario[key] = str((source.parent / scenario[key]).resolve())
    if pickup_xyz is not None:
        scenario["initial_state"]["objects"] = {"o109": dict(zip(("x", "y", "z"), pickup_xyz))}
    path = tmp_path / "scenario.yaml"
    path.write_text(yaml.safe_dump(scenario))
    process = subprocess.run(
        ["bash", "scripts/shell/run_scenario.sh", str(path),
         "--visualization", "none", "--output", str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True, timeout=135,
    )
    assert process.returncode == 0, process.stdout + process.stderr
    directory, = (tmp_path / "runs").iterdir()
    rows = [json.loads(line) for line in (directory / "executed_actions.jsonl").read_text().splitlines()]
    assert {row["action_type"] for row in rows} == {"FOLLOW", "GAZE", "PICK", "PLACE"}
    assert all(row["status"] == "SUCCESS" for row in rows)
    plan = json.loads((directory / "compiled_plan.json").read_text())
    pickup, = (action for action in plan["actions"] if action["kind"] == "PICK")
    expected_pick = scenario["initial_state"]["objects"]["o109"]
    assert pickup["target"] == pytest.approx([expected_pick[axis] for axis in ("x", "y", "z")])
    assert pickup["robot_point"][:2] != pickup["target"][:2]
    place, = (action for action in plan["actions"] if action["kind"] == "PLACE")
    assert place["robot_point"][:2] != place["target"][:2]
    state = json.loads((directory / "task_state.json").read_text())
    assert "o77" in state["inspected"]
    assert state["held_object"] is None
    world = yaml.safe_load((directory / "resolved_world.yaml").read_text())
    destination = world["navigation"]["waypoints"]["P68897"]
    assert state["objects"]["o109"] == [destination[axis] for axis in ("x", "y", "z")]


@pytest.mark.parametrize("detour", [True, False])
def test_replanning_after_route_closure(tmp_path, detour):
    dsg = tmp_path / "fixture.dsg.json"
    make_fixture(dsg)
    scenario = tmp_path / "scenario.yaml"
    events = [{"tick": 1, "type": "block_edge", "edge": ["a", "b"]}]
    if not detour:
        events.append({"tick": 1, "type": "block_edge", "edge": ["a", "d"]})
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
    plans = [json.loads(line) for line in (directory / "compiled_plans.jsonl").read_text().splitlines()]
    assert len(plans) == (2 if detour else 1)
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
        "events": [{"tick": 1, "type": "block_edge", "edge": ["p0", "p1"]}],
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
