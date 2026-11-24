"""Verify the idealized projections against the locked Spark-DSG reader."""

from pathlib import Path

import pytest

from spark_navigation_sim.io.graph_io import load_snapshot, validate_world_binding
from spark_navigation_sim.io.scenario_schema import load_yaml
from spark_navigation_sim.io.world_generation import generate

ROOT = Path(__file__).resolve().parents[2]


@pytest.mark.parametrize(("world_name", "dsg_name"), [
    ("courtyard", "mit_courtyard_ade20k_full_dsg_with_mesh.json"),
    ("office", "uhumans2_office_ade20k_full_dsg_with_mesh.json"),
])
def test_export_includes_every_place_edge_and_object(world_name, dsg_name):
    dsg = ROOT / "data/scenes/examples" / dsg_name
    graph, expected_checksum = load_snapshot(dsg)
    world, checksum = generate(dsg)
    assert checksum == expected_checksum
    assert world == load_yaml(ROOT / "data/worlds" / f"{world_name}.yaml")
    validate_world_binding(graph, world, "MESH_PLACES")

    places = graph.get_layer("MESH_PLACES")
    objects = graph.get_layer("OBJECTS")
    navigation = world["navigation"]
    assert {int(entry["dsg_node"]) for entry in navigation["waypoints"].values()} == {
        node.id.value for node in places.nodes
    }
    assert {frozenset(int(navigation["waypoints"][name]["dsg_node"]) for name in edge)
            for edge in navigation["edges"]} == {
        frozenset((edge.source, edge.target)) for edge in places.edges
    }
    assert world["objects"] == {
        node.id.str(True).lower(): dict(zip(("x", "y", "z"), node.attributes.position))
        for node in objects.nodes
    }
