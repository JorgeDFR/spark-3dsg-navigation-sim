"""Resave the two bundled graphs using the installed Spark-DSG encoding."""

import json
from pathlib import Path
from tempfile import mkdtemp

import spark_dsg

INPUT = Path("/home/spark/data/scenes/examples")
OUTPUT = Path("/home/spark/output")
FILES = (
    "mit_courtyard_ade20k_full_dsg_with_mesh.json",
    "uhumans2_office_ade20k_full_dsg_with_mesh.json",
)


def topology(graph):
    return (
        graph.num_layers(),
        graph.layer_names,
        graph.node_lookup,
        {(edge.source, edge.target) for edge in graph.edges},
    )


def main():
    directory = Path(mkdtemp(prefix="dsg_resave__", dir=OUTPUT))
    for name in FILES:
        source = spark_dsg.DynamicSceneGraph.load(INPUT / name)
        if not source.has_mesh():
            raise RuntimeError(f"{name}: expected an embedded mesh")
        destination = directory / name
        source.save(destination, include_mesh=True)
        updated = spark_dsg.DynamicSceneGraph.load(destination)
        if topology(source) != topology(updated):
            raise RuntimeError(f"{name}: layer or topology changed after reloading")
        if not updated.has_mesh() or source.mesh.to_binary() != updated.mesh.to_binary():
            raise RuntimeError(f"{name}: embedded mesh changed after reloading")
        with destination.open(encoding="utf-8") as stream:
            header = json.load(stream)["SPARK_DSG_header"]
        if header["version"] != {"major": 1, "minor": 1, "patch": 5}:
            raise RuntimeError(f"{name}: unexpected encoding {header}")
    print(directory)


if __name__ == "__main__":
    main()
