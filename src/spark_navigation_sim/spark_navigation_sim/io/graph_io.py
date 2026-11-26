"""Load and validate a Spark-DSG belief snapshot without modifying world truth."""

import hashlib
import json
import re
from math import dist, isfinite
from pathlib import Path

from .scenario_schema import InputError, load_world

POSITION_TOLERANCE_M = 0.02


def check_snapshot_path(path: Path):
    if path.suffix != ".json" or not path.is_file():
        raise InputError(f"{path}: expected a readable Spark-DSG .json file")


def snapshot_checksum(path: Path) -> str:
    check_snapshot_path(path)
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_snapshot_json(path: Path) -> tuple[dict, str]:
    check_snapshot_path(path)
    raw = path.read_bytes()
    try:
        snapshot = json.loads(raw)
    except (ValueError, RecursionError) as error:
        raise InputError(f"{path}: invalid Spark-DSG JSON: {error}") from error
    if (
        not isinstance(snapshot, dict)
        or not isinstance(snapshot.get("SPARK_DSG_header"), dict)
        or not isinstance(snapshot.get("layer_names"), dict)
        or not isinstance(snapshot.get("nodes"), list)
        or not snapshot["nodes"]
        or not isinstance(snapshot.get("edges"), list)
    ):
        raise InputError(f"{path}: expected a nonempty Spark-DSG snapshot")
    return snapshot, hashlib.sha256(raw).hexdigest()


def load_snapshot(path: Path):
    import spark_dsg

    checksum = snapshot_checksum(path)
    try:
        graph = spark_dsg.DynamicSceneGraph.load(str(path))
    except (ValueError, RuntimeError) as error:
        raise InputError(f"{path}: Spark-DSG load failed: {error}") from error
    if graph is None or not graph.num_nodes():
        raise InputError(f"{path}: empty Spark-DSG")
    return graph, checksum


def object_symbol(name: str):
    import spark_dsg

    if not re.fullmatch(r"o(?:0|[1-9][0-9]{0,16})", name) or int(name[1:]) >= 2**56:
        raise InputError(f"initial_state.objects: expected a DSG object ID such as o109, got {name!r}")
    return spark_dsg.NodeSymbol("O", int(name[1:]))


def summarize(graph) -> dict:
    return {
        "nodes": graph.num_nodes(),
        "edges": graph.num_edges(),
        "layers": {
            f"{layer.id}:{layer.partition}": {"nodes": layer.num_nodes(), "edges": layer.num_edges()}
            for layer in (*graph.layers, *graph.layer_partitions)
        },
        "layer_names": {
            name: f"{key.layer}:{key.partition}" for name, key in graph.layer_names.items()
        },
        "has_mesh": graph.has_mesh(),
    }


def validate_world_binding(graph, world_data: dict, layer_name: str) -> None:
    world = load_world(world_data)
    if not graph.has_layer(layer_name):
        raise InputError(f"graph has no {layer_name} layer")
    layer = graph.get_layer(layer_name)
    bindings = set()
    for name, xy in world.waypoints.items():
        raw = world_data["navigation"]["waypoints"][name].get("dsg_node")
        if not isinstance(raw, str) or not re.fullmatch(r"[0-9]{1,20}", raw) or int(raw) >= 2**64:
            raise InputError(f"{name}: dsg_node must be a quoted decimal uint64")
        node_id = int(raw)
        if node_id in bindings:
            raise InputError(f"{name}: duplicate graph node ID {raw}")
        bindings.add(node_id)
        node = layer.find_node(node_id)
        if node is None:
            raise InputError(f"{name}: graph node {raw} is absent from {layer_name}")
        position = tuple(map(float, node.attributes.position))
        if not all(map(isfinite, position)) or dist(xy, position[:2]) > POSITION_TOLERANCE_M:
            raise InputError(f"{name}: world XY does not match graph node {raw}")
    if world_data["navigation"]["source"] == "explicit_route_graph" and not any(
        bindings <= set(component) for component in layer.connected_components()
    ):
        raise InputError(f"bound graph nodes must be connected in {layer_name}")
