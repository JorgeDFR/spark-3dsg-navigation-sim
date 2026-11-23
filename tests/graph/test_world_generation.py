"""Geometry and route selection checks for the static world exporter."""

import json
from pathlib import Path

import numpy as np
import pytest

from spark_navigation_sim.io.scenario_schema import InputError, load_world
from spark_navigation_sim.io.world_generation import (
    MeshClearance, Settings, select_edge, world_for_edge,
)

START = (0.0, 0.0, 0.0)
GOAL = (1.0, 0.0, 0.0)


def test_mesh_clearance_requires_support_and_rejects_vertical_obstacles():
    vertices = np.array([
        [-1, -1, 0], [2, -1, 0], [2, 1, 0], [-1, 1, 0],
        [0.5, -0.1, 0], [0.5, 0.1, 0], [0.5, 0, 0.7],
    ])
    settings = Settings(0)
    assert MeshClearance(vertices, np.array([[0, 1, 2], [0, 2, 3]]), settings).check(
        START, GOAL
    ) == "clear"
    assert MeshClearance(vertices, np.array([[0, 1, 2]]), settings).check(
        START, GOAL
    ) == "missing_floor_support"
    assert MeshClearance(vertices, np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6]]), settings).check(
        START, GOAL
    ) == "obstacle"


def test_disconnected_surfaces_cannot_be_combined_into_one_floor():
    vertices = np.array([
        [-1, -1, 0], [0.5, -1, 0], [0.5, 1, 0], [-1, 1, 0],
        [0.5, -1, 0.07], [2, -1, 0.07], [2, 1, 0.07], [0.5, 1, 0.07],
    ])
    faces = np.array([[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]])
    assert MeshClearance(vertices, faces, Settings(0)).check(START, GOAL) == "missing_floor_support"


def test_idealized_selection_is_stable_and_exports_a_loadable_world():
    positions = {1: START, 2: GOAL, 3: (0, 1, 0), 4: (0, 0.6, 1)}
    edges = [(3, 1), (4, 1), (2, 1)]
    settings = Settings(0)
    assert select_edge(positions, edges, settings) == (1, 2, 1.0, {})
    assert select_edge(positions, reversed(edges), settings) == (1, 2, 1.0, {})
    data = world_for_edge(1, 2, positions, settings)
    assert load_world(data).robot.initial == START[:2]
    assert data["navigation"]["waypoints"]["goal"]["dsg_node"] == "2"
    with pytest.raises(InputError, match="no eligible edge"):
        select_edge(positions, [(1, 4)], settings)


def test_office_example_admits_a_mesh_checked_edge():
    # Exercise the geometry against the raw mesh arrays independently of the binding.
    path = Path(__file__).resolve().parents[2] / "data/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json"
    mounted = Path("/home/spark/data/examples") / path.name
    if mounted.is_file():
        path = mounted
    if not path.is_file():
        pytest.skip("office example outside the current data mount")
    data = json.loads(path.read_bytes())
    mesh = data["mesh"]
    layer = data["layer_names"]["MESH_PLACES"]
    positions = {
        node["id"]: tuple(node["attributes"]["position"])
        for node in data["nodes"]
        if node["id"] >> 56 == ord("P")
        and node["layer"] == layer["layer"] and node.get("partition", 0) == layer["partition"]
    }
    settings = Settings(1.0)
    clearance = MeshClearance(np.array(mesh["points"]), np.array(mesh["faces"]), settings)
    a, b, length, _ = select_edge(
        positions, ((edge["source"], edge["target"]) for edge in data["edges"]), settings, clearance
    )
    assert 0.5 <= length <= 1.5
    load_world(world_for_edge(a, b, positions, settings))
