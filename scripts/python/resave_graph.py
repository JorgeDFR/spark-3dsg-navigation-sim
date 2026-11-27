"""Resave one graph using the installed Spark-DSG encoding."""

import argparse
from pathlib import Path

import spark_dsg


def topology(graph):
    return (
        graph.layer_keys,
        graph.layer_names,
        graph.node_lookup,
        {frozenset((edge.source, edge.target)) for edge in graph.edges},
    )


def resave(source: Path, destination: Path):
    graph = spark_dsg.DynamicSceneGraph.load(source)
    if graph is None:
        raise ValueError("could not load the input graph")
    graph.save(destination, include_mesh=True)
    updated = spark_dsg.DynamicSceneGraph.load(destination)
    if updated is None or topology(graph) != topology(updated):
        raise ValueError("layers or topology changed after reloading")
    if graph.has_mesh() != updated.has_mesh() or (
        graph.has_mesh() and graph.mesh.to_binary() != updated.mesh.to_binary()
    ):
        raise ValueError("embedded mesh changed after reloading")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    try:
        resave(args.source, args.destination)
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"Could not resave graph: {error}\n")


if __name__ == "__main__":
    main()
