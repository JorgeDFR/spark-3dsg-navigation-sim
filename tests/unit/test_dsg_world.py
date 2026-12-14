import json
from math import dist
from pathlib import Path

import pytest

from spark_navigation_sim.domain.motion import Action, Plan, Simulation
from spark_navigation_sim.io.scenario_schema import InputError, load_scenario, load_world, load_yaml
from spark_navigation_sim.io.world_generation import generate, world_from_snapshot

ROOT = Path(__file__).resolve().parents[2]


def test_generation_preserves_disconnected_topology_and_objects():
    places = ord("P") << 56
    obj = (ord("O") << 56) + 7
    snapshot = {
        "layer_names": {"MESH_PLACES": {"layer": 3, "partition": 1}, "OBJECTS": {"layer": 2, "partition": 0}},
        "nodes": [
            {"id": places + i, "layer": 3, "partition": 1, "attributes": {"position": xyz}}
            for i, xyz in enumerate(([-1, 0, 1], [1, 0, 1], [0, -1, 2], [0, 1, 2], [2, 2, 3]))
        ] + [
            {"id": obj, "layer": 2, "attributes": {"position": [-0.5, 0, 1.05]}},
        ],
        "edges": [{"source": places + a, "target": places + b} for a, b in [(0, 1), (2, 3)]]
        + [{"source": places + 2, "target": obj}],
    }
    data = world_from_snapshot(snapshot)
    assert list(data["navigation"]["waypoints"]) == ["P0", "P1", "P2", "P3", "P4"]
    assert data["navigation"]["edges"] == [["P0", "P1"], ["P2", "P3"]]
    assert data["objects"] == {"o7": {"x": -0.5, "y": 0.0, "z": 1.05}}
    assert "initial_pose" not in data["robot"]
    world = load_world(data)
    assert world.robot.initial == (-1, 0)
    sim = Simulation(world)
    sim.submit(Plan("invalid", "hilbert", (Action("FOLLOW", ((0, 0), (0, 1))),)))
    sim.step()
    assert sim.results[-1].detail == "non_traversable_path"
    sim.submit(Plan("valid", "hilbert", (
        Action("PICK", object_id="o7", robot_point=(-1, 0, 1), target=(-0.5, 0, 1.05)),
        Action("FOLLOW", ((0, 0), (1, 0))),
    )))
    for _ in range(70):
        sim.step()
    assert [result.status for result in sim.results] == ["FAILED", "SUCCESS", "SUCCESS"]
    assert sim.held_object == "o7"
    assert "o7" in world.objects


def test_generate_rejects_non_dsg_json(tmp_path):
    path = tmp_path / "graph.json"
    path.write_text("{}")
    with pytest.raises(InputError, match="expected a nonempty Spark-DSG"):
        generate(path)


def test_mesh_aware_generation_blocks_walls_and_keeps_routes_near_unknown_floor(tmp_path):
    source = json.loads((ROOT / "tests/fixtures/scenes/scene_graph.json").read_text())
    dsg = tmp_path / "mesh.json"
    source.pop("mesh", None)
    dsg.write_text(json.dumps(source))
    with pytest.raises(InputError, match="requires an embedded triangle mesh"):
        generate(dsg)

    z = source["nodes"][0]["attributes"]["position"][2]
    source["mesh"] = {
        "points": [[-0.5, -0.10, z], [1.5, -0.10, z], [1.5, 1.5, z], [-0.5, 1.5, z],
                   [0.5, 0.55, z], [0.5, 1.5, z], [0.5, 1.5, z + 1], [0.5, 0.55, z + 1]],
        "faces": [[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]],
    }
    dsg.write_text(json.dumps(source))
    generated, checksum = generate(dsg)
    nav = generated["navigation"]
    assert nav["source"] == "dsg_mesh_clearance"
    assert nav["source_dsg_sha256"] == checksum
    assert set(map(tuple, nav["edges"])) == {("P0", "P1"), ("P0", "P3"), ("P1", "P2")}
    assert load_world(generated).certified_clearance_radius == 0.3
    assert ["P2", "P3"] in generate(dsg, mode="legacy")[0]["navigation"]["edges"]

    actions = ROOT / "tests/fixtures/actions/follow_route.yaml"
    scenario = tmp_path / "mesh.yaml"
    scenario.write_text(
        "schema_version: 1\nscenario_id: mesh\nmax_duration_s: 12\ngenerate_world: true\n"
        "world_generation: {footprint_radius_m: 0.25}\n"
        "initial_state:\n  robot_pose: {x: 0, y: 0, yaw: 0}\n"
        f"dsg: {dsg}\nactions: {actions}\n"
    )
    loaded = load_scenario(scenario)
    assert loaded.world.robot.radius == loaded.world.certified_clearance_radius == 0.25
    assert loaded.world_data["navigation"]["source"] == "dsg_mesh_clearance"


@pytest.mark.parametrize(("name", "statuses", "reason", "min_distance"), [
    ("corridor_checkpoints", ("SUCCESS",) * 6, "waypoints_reached", 9),
    ("corridor_closure", ("SUCCESS",) * 4 + ("FAILED", "PREEMPTED"), "blocked_path", 6),
    ("inspect_and_relocate", ("SUCCESS",) * 12, "inspection_completed", 9.5),
    ("walk_and_turn", ("SUCCESS",) * 4, "inspection_completed", 1.9),
    ("carry_low", ("SUCCESS",) * 3, "object_placed", 0.9),
    ("carry_elevated", ("SUCCESS",) * 3, "object_placed", 0.9),
])
def test_bundled_validation_missions(name, statuses, reason, min_distance):
    path = ROOT / "scenarios/validation" / f"{name}.yaml"
    config = load_scenario(path)
    physics = load_scenario(path, simulator="physics")
    assert (physics.plan, physics.events) == (config.plan, config.events)
    assert physics.world_data == config.world_data
    sim = Simulation(config.world, config.events)
    sim.submit(config.plan)
    for _ in range(config.max_ticks):
        if sim.active is None:
            break
        sim.step()
    assert sim.active is None
    assert sim.distance >= min_distance
    assert tuple(result.status for result in sim.results) == statuses
    terminal = next((result for result in sim.results if result.status == "FAILED"), sim.results[-1])
    assert terminal.detail == reason
    if name == "corridor_closure":
        assert sim.point == config.plan.actions[3].points[-1]
    if name.startswith("carry_"):
        assert sim.held_object is None
        assert sim.objects["parcel"] == config.plan.actions[-1].target
    if name == "inspect_and_relocate":
        assert sim.inspected == {"o363", "o372", "o380"}
        assert sim.held_object is None
        placement = next(action for action in config.plan.actions if action.kind == "PLACE")
        assert placement.target == config.plan.actions[-1].target
        assert sim.objects["o380"] == config.plan.actions[-1].target
        assert dist(sim.objects["o380"], config.world.objects["o380"]) > 0.5


def test_scenario_can_generate_world_at_load_time(tmp_path):
    scenario = tmp_path / "scenario.yaml"
    scenario.write_text(
        "schema_version: 1\nscenario_id: generated\nmax_duration_s: 12\ngenerate_world: true\n"
        "world_generation: {mode: legacy}\n"
        "initial_state:\n  robot_pose: {x: 1, y: 0, yaw: 1}\n"
        f"dsg: {ROOT / 'tests/fixtures/scenes/scene_graph.json'}\n"
        f"actions: {ROOT / 'tests/fixtures/actions/follow_route.yaml'}\n"
    )
    world = load_scenario(scenario).world
    assert (world.robot.initial, world.robot.yaw) == ((1, 0), 1)
    assert world.waypoints == {"P0": (0, 0), "P1": (1, 0), "P2": (1, 1), "P3": (0, 1)}
    assert set(world.edges) == {("P0", "P1"), ("P0", "P3"), ("P1", "P2"), ("P2", "P3")}


@pytest.mark.parametrize(("name", "pattern", "mode", "counts"), [
    ("office", "uhumans*.json", "mesh_aware", (1166, 2801, 177)),
    ("courtyard", "mit*.json", "legacy", (571, 2387, 33)),
])
def test_bundled_exports_match_source_snapshots(name, pattern, mode, counts):
    path = next((ROOT / "data/scenes/examples").glob(pattern))
    world, _ = generate(path, mode=mode)
    navigation = world["navigation"]
    assert (len(navigation["waypoints"]), len(navigation["edges"]), len(world["objects"])) == counts
    assert world == load_yaml(ROOT / "data/worlds" / f"{name}.yaml")
