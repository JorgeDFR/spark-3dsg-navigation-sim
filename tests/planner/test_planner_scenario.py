"""Exercise the locked planner through the public scenario entry point."""

import json
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]


def make_fixture(path: Path) -> None:
    import spark_dsg

    graph = spark_dsg.DynamicSceneGraph()
    layer_name = spark_dsg.DsgLayers.MESH_PLACES
    layer_key = spark_dsg.DsgLayers.name_to_layer_id(layer_name)
    graph.add_layer(layer_key.layer, layer_key.partition, layer_name)
    positions = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    node_ids = []
    for index, (x, y) in enumerate(positions):
        node_id = spark_dsg.NodeSymbol("P", index).value
        attributes = spark_dsg.PlaceNodeAttributes()
        attributes.position = [x, y, 0.0]
        if not graph.add_node(layer_name, node_id, attributes):
            raise RuntimeError(f"cannot add fixture node P{index}")
        node_ids.append(node_id)
    for left, right in zip(node_ids, node_ids[1:] + node_ids[:1]):
        if not graph.insert_edge(left, right):
            raise RuntimeError("cannot add fixture edge")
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


@pytest.mark.parametrize("simulator", ["minimalist", pytest.param("physics", marks=pytest.mark.physics)])
@pytest.mark.parametrize(("name", "checkpoints", "finish"), [
    ("office_eastbound_checkpoints", ("P65233", "P65230"), "P65229"),
    ("office_corner_survey", ("P194613", "P194615"), "P195521"),
    ("courtyard_diagonal_sweep", ("P83730", "P83729"), "P5951"),
])
def test_pddl_scenario_visits_checkpoints_and_finishes(name, checkpoints, finish, simulator, tmp_path):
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
    assert len(rows) >= 3
    assert all(row["status"] == "SUCCESS" and row["action_type"] == "FOLLOW" for row in rows)
    reached = {tuple(point) for row in rows for point in row["reached"]}
    assert reached.issuperset(expected[name] for name in checkpoints)
    assert tuple(rows[-1]["reached"][-1]) == expected[finish]
    metrics = json.loads((directory / "metrics.json").read_text())
    assert metrics["goal_position_error_m"] <= (0.09 if simulator == "physics" else 0)


@pytest.mark.parametrize("pickup_xyz", [None, [-5.5192413330078125, 38.42173767089844, 1.2]])
def test_office_pddl_scenario_inspects_and_relocates(tmp_path, pickup_xyz):
    source = ROOT / "scenarios/planning/office_test.yaml"
    scenario = yaml.safe_load(source.read_text())
    for key in ("dsg", "world"):
        scenario[key] = str((source.parent / scenario[key]).resolve())
    if pickup_xyz is not None:
        scenario["initial_state"]["objects"] = {"o109": pickup_xyz}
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
    if pickup_xyz is not None:
        plan = json.loads((directory / "compiled_plan.json").read_text())
        pickup, = (action for action in plan["actions"] if action["kind"] == "PICK")
        assert pickup["target"] == pytest.approx(pickup_xyz)
    state = json.loads((directory / "task_state.json").read_text())
    assert "o77" in state["inspected"]
    assert state["held_object"] is None
    world = yaml.safe_load((directory / "resolved_world.yaml").read_text())
    destination = world["navigation"]["waypoints"]["P68897"]
    assert state["objects"]["o109"] == [destination[axis] for axis in ("x", "y", "z")]
