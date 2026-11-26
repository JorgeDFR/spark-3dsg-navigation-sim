"""Commit simulated manipulation to the session's Neo4j graph."""

import os
from contextlib import contextmanager
from math import dist, isfinite

from .graph_io import object_symbol

PICK = """
MATCH (g:SimulationGraph {runId: $run_id})-[present:HAS_OBJECT]->(o:Object {nodeId: $node_id})
DELETE present
CREATE (g)-[:HOLDS_OBJECT]->(o)
RETURN count(o) AS changed
"""

PLACE = """
MATCH (g:SimulationGraph {runId: $run_id})-[held:HOLDS_OBJECT]->(o:Object {nodeId: $node_id})
WITH g, held, o, point({x: $x, y: $y, z:
    CASE WHEN $bbox_bottom_offset IS NULL THEN $z
         ELSE $z + $bbox_bottom_offset + (o.center.z - o.bbox_center.z)
    END
}) AS target
SET o.bbox_center = point({
    x: o.bbox_center.x + (target.x - o.center.x),
    y: o.bbox_center.y + (target.y - o.center.y),
    z: o.bbox_center.z + (target.z - o.center.z)
}), o.center = target, o.attachmentSources = $sources, o.attachmentTargets = $targets
DELETE held
CREATE (g)-[:HAS_OBJECT]->(o)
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
def manipulation_writer(graph, run_id):
    from neo4j import GraphDatabase

    auth = (os.environ["HERACLES_NEO4J_USERNAME"], os.environ["HERACLES_NEO4J_PASSWORD"])
    with GraphDatabase.driver(os.environ["HERACLES_NEO4J_URI"], auth=auth, connection_timeout=5,
                              connection_acquisition_timeout=5) as driver:
        def write(action):
            node_id = object_symbol(action.object_id).value
            parameters = {"run_id": run_id, "node_id": str(node_id)}
            query = PICK
            if action.kind == "PLACE":
                attachments = placement_attachments(graph, node_id, action.target)
                box = graph.get_node(node_id).attributes.bounding_box
                # Use world-space corners so tilted boxes rest on their lowest point.
                bottom_offset = None
                if box.is_valid():
                    bottom_offset = float(box.world_P_center[2] - min(corner[2] for corner in box.corners()))
                parameters.update(zip("xyz", action.target, strict=True))
                parameters.update(bbox_bottom_offset=bottom_offset, sources=list(attachments),
                                  targets=list(attachments.values()))
                query = PLACE
            with driver.session(database="neo4j") as session, session.begin_transaction(timeout=5) as transaction:
                result = transaction.run(query, parameters).single(strict=True)
                if result["changed"] != 1:
                    raise RuntimeError(f"Heracles could not commit {action.kind} for {action.object_id}")
                transaction.commit()

        yield write
