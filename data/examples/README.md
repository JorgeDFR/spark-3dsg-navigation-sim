# Example scene graphs

These mesh-bearing Spark-DSG JSON files are reference outputs from
`spark-3dsg-pipeline`. Both use the full ADE20K taxonomy and the hierarchical
visualization profile. [Upstream example files](https://github.com/JorgeDFR/spark-3dsg-pipeline/tree/553633c834716df29c05f01033e3c37a5b6925e3/examples/dsg)

| Scene | File |
| --- | --- |
| MIT Courtyard | [Graph](mit_courtyard_ade20k_full_dsg_with_mesh.json) |
| uHumans2 Office | [Graph](uhumans2_office_ade20k_full_dsg_with_mesh.json) |

The default Compose mount makes the files available read-only under
`/home/spark/data/examples/`. The graph profile uses them to test replay of an
existing scene graph. Navigation also requires a separate authored world.

After `make build PROFILE=graph`, inspect a graph or run the replay test:

```bash
make inspect DSG=/home/spark/data/examples/mit_courtyard_ade20k_full_dsg_with_mesh.json
make test-integration PROFILE=graph \
  DSG=/home/spark/data/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

The two files total about 107 MiB. Git suppresses their textual diffs, and
Docker excludes the data directory from its build context.
