"""Load and validate a Spark-DSG belief snapshot without modifying world truth."""

import hashlib
import json
import re
from math import dist, isfinite
from pathlib import Path

from .scenario_schema import MESH_NAVIGATION, InputError, load_world, xyz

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


def object_symbol(name: str, label="initial_state.object_positions"):
    import spark_dsg

    if not isinstance(name, str) or not re.fullmatch(r"o(?:0|[1-9][0-9]{0,16})", name) or int(name[1:]) >= 2**56:
        raise InputError(f"{label}: expected a DSG object ID such as o109, got {name!r}")
    return spark_dsg.NodeSymbol("O", int(name[1:]))


def snapshot_label_names(snapshot, layer_name):
    layer = snapshot["layer_names"].get(layer_name)
    key = f"_l{layer['layer']}p{layer['partition']}" if layer else layer_name
    return dict(snapshot.get("metadata", {}).get("labelspaces", {}).get(key, []))


def apply_object_positions(graph, overrides):
    for name, value in overrides.items():
        node_id = object_symbol(name).value
        node = graph.get_layer("OBJECTS").find_node(node_id) if graph.has_layer("OBJECTS") else None
        if node is None:
            raise InputError(f"initial_state.object_positions: {name} is absent from the DSG OBJECTS layer")
        attrs = node.attributes
        position = xyz(value, name)
        box = attrs.bounding_box
        if box.is_valid():
            box.world_P_center = [
                float(c + p - q) for c, p, q in zip(box.world_P_center, position, attrs.position)
            ]
        attrs.position = list(position)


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


def validate_navigation_source(world_data, checksum):
    navigation = world_data["navigation"]
    if navigation["source"] == MESH_NAVIGATION and navigation["source_dsg_sha256"] != checksum:
        raise InputError("mesh-aware world was generated from a different DSG; regenerate the world")


def bound_nodes(navigation):
    nodes = {}
    seen = set()
    for name, point in navigation["waypoints"].items():
        raw = point.get("dsg_node")
        if not isinstance(raw, str) or not re.fullmatch(r"[0-9]{1,20}", raw) or int(raw) >= 2**64:
            raise InputError(f"{name}: dsg_node must be a quoted decimal uint64")
        node_id = int(raw)
        if node_id in seen:
            raise InputError(f"{name}: duplicate graph node ID {raw}")
        nodes[name] = node_id
        seen.add(node_id)
    return nodes


def validate_world_binding(graph, world_data: dict, layer_name: str) -> None:
    world = load_world(world_data)
    if not graph.has_layer(layer_name):
        raise InputError(f"graph has no {layer_name} layer")
    layer = graph.get_layer(layer_name)
    nodes = bound_nodes(world_data["navigation"])
    for name, node_id in nodes.items():
        xy = world.waypoints[name]
        node = layer.find_node(node_id)
        if node is None:
            raise InputError(f"{name}: graph node {node_id} is absent from {layer_name}")
        position = tuple(map(float, node.attributes.position))
        if not all(map(isfinite, position)) or dist(xy, position[:2]) > POSITION_TOLERANCE_M:
            raise InputError(f"{name}: world XY does not match graph node {node_id}")
    if world_data["navigation"]["source"] == "explicit_route_graph" and not any(
        set(nodes.values()) <= set(component) for component in layer.connected_components()
    ):
        raise InputError(f"bound graph nodes must be connected in {layer_name}")


def apply_world_navigation(graph, world_data, checksum):
    """Apply the generated static navigation to a process-local Spark-DSG."""
    layer_name = "MESH_PLACES"
    navigation = world_data["navigation"]
    if navigation["source"] != MESH_NAVIGATION:
        validate_world_binding(graph, world_data, layer_name)
        return

    import spark_dsg

    world = load_world(world_data)
    validate_navigation_source(world_data, checksum)
    if not graph.has_layer(layer_name):
        raise InputError(f"graph has no {layer_name} layer")
    layer = graph.get_layer(layer_name)
    nodes = bound_nodes(navigation)
    wanted_edges = {tuple(sorted((nodes[a], nodes[b]))) for a, b in world.edges}
    wanted_nodes = {node_id for edge in wanted_edges for node_id in edge}
    if wanted_nodes != set(nodes.values()):
        raise InputError("mesh-aware navigation contains an isolated waypoint")

    additions = {}
    symbols = set()
    for name, node_id in nodes.items():
        symbol = spark_dsg.NodeSymbol(node_id)
        if name != symbol.str(True) or name.lower() in symbols:
            raise InputError(f"{name}: invalid or ambiguous mesh-aware waypoint symbol")
        symbols.add(name.lower())
        if name not in world.elevations:
            raise InputError(f"{name}: mesh-aware navigation needs waypoint Z")
        xyz = (*world.waypoints[name], world.elevations[name])
        node = layer.find_node(node_id)
        if node is None:
            if symbol.category != "P" or graph.has_node(node_id):
                raise InputError(f"{name}: new MeshPlace ID conflicts with the source graph")
            additions[node_id] = xyz
        elif dist(xyz, tuple(map(float, node.attributes.position))) > POSITION_TOLERANCE_M:
            raise InputError(f"{name}: mesh-aware waypoint position does not match the source graph")

    for node_id in sorted(node.id.value for node in layer.nodes if node.id.value not in wanted_nodes):
        if not graph.remove_node(node_id):
            raise InputError(f"could not remove rejected MeshPlace {node_id}")
    existing_edges = {tuple(sorted((edge.source, edge.target))) for edge in layer.edges}
    for a, b in sorted(existing_edges - wanted_edges):
        if not graph.remove_edge(a, b):
            raise InputError(f"could not remove rejected MeshPlace edge {a}–{b}")
    labelspace = graph.get_labelspace(layer_name)
    floor_label = min((key for key, name in labelspace.labels_to_names.items() if name == "floor"),
                      default=None) if labelspace else None
    for node_id, xyz in additions.items():
        attrs = spark_dsg.Place2dNodeAttributes()
        attrs.position = xyz
        attrs.is_predicted = True
        if floor_label is not None:
            attrs.semantic_label = floor_label
        if not graph.add_node(layer_name, node_id, attrs):
            raise InputError(f"could not add generated MeshPlace {node_id}")
    for a, b in sorted(wanted_edges - existing_edges):
        if not graph.insert_edge(a, b):
            raise InputError(f"could not add generated MeshPlace edge {a}–{b}")
    validate_world_binding(graph, world_data, layer_name)
    effective_edges = {tuple(sorted((edge.source, edge.target))) for edge in layer.edges}
    if effective_edges != wanted_edges:
        raise InputError("effective MeshPlace edges differ from the generated world")
