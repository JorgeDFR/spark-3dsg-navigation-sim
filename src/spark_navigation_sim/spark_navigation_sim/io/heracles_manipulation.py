"""Commit simulated manipulation to the session's Neo4j graph."""

from contextlib import contextmanager
from math import dist, isfinite

from .graph_io import object_symbol

from .heracles_scene import connections, database, write_relationships

PICK = """
MATCH (r:Robot {name: $robot}), (o:Object {nodeSymbol: $symbol})
WHERE NOT EXISTS { MATCH (r)-[:HOLDS]->(:Object) }
  AND NOT EXISTS { MATCH (:Robot)-[:HOLDS]->(o) }
CREATE (r)-[:HOLDS]->(o)
WITH o
OPTIONAL MATCH (o)-[edge:CONTAINS|OBJECT_CONNECTED]-()
DELETE edge
RETURN count(DISTINCT o) AS changed
"""

PLACE = """
MATCH (:Robot {name: $robot})-[held:HOLDS]->(o:Object {nodeSymbol: $symbol})
WITH held, o, point({x: $x, y: $y, z:
    CASE WHEN $bbox_bottom_offset IS NULL OR o.bbox_center IS NULL THEN $z
         ELSE $z + $bbox_bottom_offset + (o.center.z - o.bbox_center.z)
    END
}) AS target
SET o.bbox_center = point({
    x: o.bbox_center.x + (target.x - o.center.x),
    y: o.bbox_center.y + (target.y - o.center.y),
    z: o.bbox_center.z + (target.z - o.center.z)
}), o.center = target
DELETE held
RETURN count(o) AS changed
"""


def placement_attachments(graph, node_id, target):
    """Keep the original place layer for each attachment."""
    import spark_dsg

    node = graph.get_layer(spark_dsg.DsgLayers.OBJECTS).find_node(node_id)
    if node is None:
        raise RuntimeError(f"Object {node_id} is absent from the source DSG")
    parents = set(node.parents())
    attachments = {}
    for name in (spark_dsg.DsgLayers.PLACES, spark_dsg.DsgLayers.MESH_PLACES):
        if not graph.has_layer(name):
            continue
        layer = graph.get_layer(name)
        sources = sorted(parent for parent in parents if layer.find_node(parent) is not None)
        if not sources:
            continue
        places = ((place.id.value, tuple(place.attributes.position)) for place in layer.nodes)
        candidates = (
            (dist(target, position), place_id)
            for place_id, position in places if all(map(isfinite, position))
        )
        _, nearest = min(candidates, default=(float("inf"), None))
        if nearest is None:
            raise RuntimeError(f"No finite placement anchor in the DSG {name} layer")
        attachments.update((str(source), str(nearest)) for source in sources)
    return attachments


@contextmanager
def manipulation_writer(graph, robot):
    from spark_dsg import NodeSymbol

    with database() as driver:
        object_edges = None

        def write(action):
            nonlocal object_edges
            symbol = object_symbol(action.object_id)
            parameters = {"robot": robot, "symbol": symbol.str(True)}
            query = PICK
            edges = []
            if action.kind == "PLACE":
                query = PLACE
                attachments = placement_attachments(graph, symbol.value, action.target)
                targets = {NodeSymbol(int(source)).str(True): NodeSymbol(int(target)).str(True)
                           for source, target in attachments.items()}
                box = graph.get_node(symbol.value).attributes.bounding_box
                bottom_offset = None
                if box.is_valid():
                    bottom_offset = float(box.world_P_center[2] - min(corner[2] for corner in box.corners()))
                parameters.update(zip("xyz", action.target, strict=True))
                parameters["bbox_bottom_offset"] = bottom_offset
                if object_edges is None:
                    object_edges = [edge for edge in connections(graph) if "Object" in edge[1:3]]
                for relationship, left, right, source, target in object_edges:
                    if parameters["symbol"] in (source, target):
                        edges.append((relationship, left, right, targets.get(source, source), target))
            with driver.session(database="neo4j") as session, session.begin_transaction(timeout=5) as transaction:
                result = transaction.run(query, parameters).single(strict=True)
                if result["changed"] != 1:
                    raise RuntimeError(f"Heracles could not commit {action.kind} for {action.object_id}")
                write_relationships(transaction, edges, available_only=True)
                transaction.commit()

        yield write
