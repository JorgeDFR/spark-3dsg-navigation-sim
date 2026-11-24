# Bundled scene graphs

The Office and Courtyard examples are mesh-bearing Spark-DSG JSON snapshots from the Spark 3DSG pipeline. Both use the ADE20K taxonomy. [Source examples](https://github.com/JorgeDFR/spark-3dsg-pipeline/tree/553633c834716df29c05f01033e3c37a5b6925e3/examples/dsg)

| Scene | Scene graph | Reusable world |
| --- | --- | --- |
| uHumans2 Office | [Office graph](uhumans2_office_ade20k_full_dsg_with_mesh.json) | [Office world](../../worlds/office.yaml) |
| MIT Courtyard | [Courtyard graph](mit_courtyard_ade20k_full_dsg_with_mesh.json) | [Courtyard world](../../worlds/courtyard.yaml) |

With the default data mount, inspect either graph from the repository root after building the core image.

```bash
make inspect DSG=/home/spark/data/scenes/examples/mit_courtyard_ade20k_full_dsg_with_mesh.json
```

See the [mission list](../../../README.md#choose-a-mission) to run a bundled scenario. See the [scenario guide](../../../docs/SCENARIO_FORMAT.md#use-your-own-scene-graph) to use another snapshot.
