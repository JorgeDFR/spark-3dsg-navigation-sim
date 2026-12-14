"""Project a Spark-DSG into the Heracles Cypher schema."""

import os
from contextlib import contextmanager
from math import isfinite

LAYERS = {
    "OBJECTS": ("Object", "OBJECT_CONNECTED"),
    "PLACES": ("Place", "PLACE_CONNECTED"),
    "MESH_PLACES": ("MeshPlace", "MESH_PLACE_CONNECTED"),
    "ROOMS": ("Room", "ROOM_CONNECTED"),
    "BUILDINGS": ("Building", "BUILDING_CONNECTED"),
}
PARENTS = {
    "Object": ("Place", "MeshPlace"),
    "Place": ("Room",),
    "MeshPlace": ("Room",),
    "Room": ("Building",),
}
LABELS = tuple(label for label, _ in LAYERS.values()) + ("Robot",)
OBJECT_PLANNING = "object_planning"
HELD_OBJECT_PLANNING = "held_object_planning"
CLEAR_SCENE = "MATCH (n:" + "|".join(LABELS) + ") DETACH DELETE n"
POSE = """
MERGE (r:Robot {name: $name})
SET r.position = point($position), r.qx = $qx, r.qy = $qy, r.qz = $qz, r.qw = $qw
"""


@contextmanager
def database():
    from neo4j import GraphDatabase

    auth = (os.environ["HERACLES_NEO4J_USERNAME"], os.environ["HERACLES_NEO4J_PASSWORD"])
    with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth, connection_timeout=5,
                              connection_acquisition_timeout=5) as driver:
        yield driver


def point_map(values):
    xyz = tuple(map(float, values))
    return dict(zip("xyz", xyz, strict=True)) if all(map(isfinite, xyz)) else None


def set_planning_metadata(metadata, key, flags):
    values = dict(metadata.get())
    if flags:
        values[key] = flags
    elif key in values:
        del values[key]
    else:
        return
    metadata.set(values)


def heracles_layers(graph):
    # Some snapshots alias a 3D places name to a mesh-place layer.
    seen = set()
    for name in ("OBJECTS", "MESH_PLACES", "PLACES", "ROOMS", "BUILDINGS"):
        if graph.has_layer(name):
            layer = graph.get_layer(name)
            key = (layer.id, layer.partition)
            if key not in seen:
                seen.add(key)
                yield name, layer


def connections(graph):
    """Build Heracles sibling and parent-to-child relationships."""
    nodes = {}
    for name, layer in heracles_layers(graph):
        label, sibling_type = LAYERS[name]
        for node in layer.nodes:
            nodes[node.id.value] = (node, label, sibling_type)
    for node, label, sibling_type in nodes.values():
        symbol = node.id.str(True)
        for sibling in node.siblings():
            if sibling in nodes and nodes[sibling][1] == label:
                yield sibling_type, label, label, symbol, nodes[sibling][0].id.str(True)
        for parent in node.parents():
            if parent in nodes and nodes[parent][1] in PARENTS.get(label, ()):
                parent_node, parent_label, _ = nodes[parent]
                yield "CONTAINS", parent_label, label, parent_node.id.str(True), symbol


def write_relationships(tx, edges, *, available_only=False):
    groups = {}
    for relationship, left, right, source, target in edges:
        groups.setdefault((relationship, left, right), []).append({"source": source, "target": target})
    for (relationship, left, right), rows in groups.items():
        # Relationship types and labels come from the schema definitions above.
        guard = ("WHERE NOT EXISTS { MATCH (:Robot)-[:HOLDS]->(a) } "
                 "AND NOT EXISTS { MATCH (:Robot)-[:HOLDS]->(b) }") if available_only else ""
        tx.run(f"""
            UNWIND $rows AS row
            MATCH (a:{left} {{nodeSymbol: row.source}}), (b:{right} {{nodeSymbol: row.target}})
            {guard}
            MERGE (a)-[:{relationship}]->(b)
        """, rows=rows).consume()


def replace_scene(db, graph, pose, *, object_planning):
    rows_by_label = {}
    for name, layer in heracles_layers(graph):
        label, _ = LAYERS[name]
        labelspace = graph.get_labelspace(name)
        classes = labelspace.labels_to_names if labelspace else {}
        rows = []
        for node in layer.nodes:
            attrs = node.attributes
            symbol = node.id.str(True)
            if not symbol[0].isascii() or not symbol[0].isalpha():
                raise ValueError(f"{label} node {node.id.value} has no reversible Spark-DSG symbol")
            row = {"symbol": symbol, "center": point_map(attrs.position), "properties": {}}
            if label in ("Object", "Room", "MeshPlace"):
                row["properties"]["class"] = classes.get(getattr(attrs, "semantic_label", None))
            if label == "Object":
                row["properties"]["name"] = attrs.name
                row["properties"].update(object_planning.get(symbol.lower(), {}))
                row["bbox_center"] = point_map(attrs.bounding_box.world_P_center)
                row["bbox_dim"] = point_map(attrs.bounding_box.dimensions)
            rows.append(row)
        rows_by_label[label] = rows
    edges = list(connections(graph))

    def write(tx):
        tx.run(CLEAR_SCENE).consume()
        for label, rows in rows_by_label.items():
            box = ", n.bbox_center = point(row.bbox_center), n.bbox_dim = point(row.bbox_dim)" if label == "Object" else ""
            tx.run(f"""
                UNWIND $rows AS row
                CREATE (n:{label} {{nodeSymbol: row.symbol}})
                SET n += row.properties, n.center = point(row.center){box}
            """, rows=rows).consume()
        write_relationships(tx, edges)
        tx.run(POSE, **pose).consume()

    with db.session(database="neo4j") as session:
        session.execute_write(write)
