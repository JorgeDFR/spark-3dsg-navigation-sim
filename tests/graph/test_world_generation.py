"""Verify the idealized projections against the locked Spark-DSG reader."""

from pathlib import Path

import pytest

from spark_navigation_sim.io.graph_io import apply_world_navigation, load_snapshot, validate_world_binding
from spark_navigation_sim.io.scenario_schema import InputError, load_yaml
from spark_navigation_sim.io.world_generation import generate

ROOT = Path(__file__).resolve().parents[2]


def test_legacy_export_includes_every_place_edge_and_object():
    dsg = ROOT / "data/scenes/examples/mit_courtyard_ade20k_full_dsg_with_mesh.json"
    graph, expected_checksum = load_snapshot(dsg)
    world, checksum = generate(dsg, mode="legacy")
    assert checksum == expected_checksum
    assert world == load_yaml(ROOT / "data/worlds/courtyard.yaml")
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


def test_mesh_aware_world_rebuilds_the_in_memory_navigation():
    dsg = ROOT / "data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json"
    graph, checksum = load_snapshot(dsg)
    world, source = generate(dsg)
    assert world == load_yaml(ROOT / "data/worlds/office.yaml")
    layer = graph.get_layer("MESH_PLACES")
    original_nodes = {node.id.value for node in layer.nodes}
    original_objects = graph.get_layer("OBJECTS").num_nodes()
    assert source == checksum
    with pytest.raises(InputError, match="different DSG"):
        apply_world_navigation(graph, world, "0" * 64)
    assert {node.id.value for node in layer.nodes} == original_nodes

    apply_world_navigation(graph, world, checksum)
    navigation = world["navigation"]
    bindings = {name: int(point["dsg_node"]) for name, point in navigation["waypoints"].items()}
    assert set(bindings.values()) - original_nodes
    assert original_nodes - set(bindings.values())
    assert {node.id.value for node in layer.nodes} == set(bindings.values())
    assert {frozenset((edge.source, edge.target)) for edge in layer.edges} == {
        frozenset((bindings[a], bindings[b])) for a, b in navigation["edges"]
    }
    assert graph.get_layer("OBJECTS").num_nodes() == original_objects
    apply_world_navigation(graph, world, checksum)
