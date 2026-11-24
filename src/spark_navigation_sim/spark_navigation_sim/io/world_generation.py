"""Project a static Spark-DSG snapshot into an idealized simulator world."""

import argparse
from pathlib import Path
from tempfile import mkdtemp

import yaml

from .graph_io import read_snapshot_json
from .scenario_schema import InputError, load_world, number

OUTPUT_ROOT = Path("/home/spark/output")
PLACE_LAYER = "MESH_PLACES"
OBJECT_LAYER = "OBJECTS"


def read_layer(snapshot, name, *, required=False):
    key = snapshot["layer_names"].get(name)
    if key is None:
        if required:
            raise InputError(f"graph has no {name} layer")
        return {}

    positions = {}
    for node in snapshot["nodes"]:
        if (node["layer"], node.get("partition", 0)) != (key["layer"], key["partition"]):
            continue
        node_id = node["id"]
        if type(node_id) is not int or not 0 <= node_id < 2**64 or node_id in positions:
            raise InputError(f"{name}: invalid or duplicate node ID {node_id}")
        position = node["attributes"]["position"]
        if not isinstance(position, list) or len(position) != 3:
            raise InputError(f"{name} node {node_id}: expected an XYZ position")
        positions[node_id] = tuple(number(value, f"{name} node {node_id} position") for value in position)
    return positions


def node_name(node_id):
    """Use the same category and index as Spark-DSG's NodeSymbol."""
    return f"{chr(node_id >> 56)}{node_id & ((1 << 56) - 1)}"


def world_from_snapshot(snapshot):
    places = read_layer(snapshot, PLACE_LAYER, required=True)
    objects = read_layer(snapshot, OBJECT_LAYER)
    edges = set()
    for edge in snapshot["edges"]:
        a, b = edge["source"], edge["target"]
        if a in places and b in places:
            edges.add((min(a, b), max(a, b)))
    if not edges:
        raise InputError(f"{PLACE_LAYER} contains no traversal edges")

    def coordinates(position):
        return dict(zip(("x", "y", "z"), position))

    object_positions = {node_name(node).lower(): coordinates(objects[node]) for node in sorted(objects)}
    if len(object_positions) != len(objects):
        raise InputError(f"{OBJECT_LAYER} contains duplicate lowercase object symbols")
    return {
        "schema_version": 1,
        "world_id": "generated_dsg",
        "frame_id": "hilbert/map",
        "robot": {
            "name": "hilbert",
            "max_linear_speed_mps": 0.5,
            "max_angular_speed_radps": 1.0,
            "goal_tolerance_m": 0.20,
            "footprint_radius_m": 0.30,
        },
        "navigation": {
            "source": "dsg_mesh_places",
            "waypoints": {
                node_name(node): {**coordinates(places[node]), "dsg_node": str(node)}
                for node in sorted(places)
            },
            "edges": [[node_name(a), node_name(b)] for a, b in sorted(edges)],
        },
        "objects": object_positions,
    }


def generate(path: Path) -> tuple[dict, str]:
    snapshot, checksum = read_snapshot_json(path)
    try:
        world = world_from_snapshot(snapshot)
    except InputError:
        raise
    except (AttributeError, KeyError, TypeError, ValueError) as error:
        raise InputError(f"{path}: invalid Spark-DSG snapshot: {error}") from error
    load_world(world)
    return world, checksum


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dsg", type=Path)
    args = parser.parse_args()
    try:
        world, _ = generate(args.dsg)
    except (InputError, OSError) as error:
        parser.error(str(error))
    root = OUTPUT_ROOT / "worlds"
    root.mkdir(parents=True, exist_ok=True)
    directory = Path(mkdtemp(prefix="dsg__", dir=root))
    world_path = directory / "world.yaml"
    world_path.write_text(yaml.safe_dump(world, sort_keys=False), encoding="utf-8")
    print(world_path)


if __name__ == "__main__":
    main()
