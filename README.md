# Spark 3D Scene Graph navigation simulator

This repository implements a CPU-only, headless executor for upstream DCIST `FOLLOW` commands. It drives a kinematic robot along an authored route graph, checks each movement increment, and records both the terminal ROS results and the simulated pose trace.

The core build, 23 Docker tests, installed interface report, and both smoke scenarios passed on a Linux Docker host. The graph profile also passed all three Docker tests with the uHumans2 Office artifact. The author-fork planner profile passed its synthetic end-to-end acceptance. The real-artifact planner run also passed with a mesh-checked world generated from the bundled uHumans2 Office graph. [Validation status](docs/VALIDATION.md)

## Running core on Linux

Use Docker Engine with the Docker Compose plugin and GNU Make. `make` defaults the container UID/GID to the invoking user. If using Compose directly with other IDs, set `HOST_UID` and `HOST_GID` in `.env` or the environment. Create custom bind directories in advance and give the invoking user write access to the output directory. Required inputs are read-only. The default output directory is `./output`.

Run the acceptance sequence on a Docker-capable host:

```bash
cp .env.example .env
make check-compose
make build PROFILE=core
make test
make interfaces
make smoke
```

Runtime uses host networking for ROS discovery and defaults to domain 42. Use an unused `ROS_DOMAIN_ID` when sharing a host with other ROS experiments. Smoke runs two local scenarios with finite timeouts and uses no external map or service.

```bash
make validate SCENARIO=scenarios/static_follow.yaml
make run PROFILE=core SCENARIO=scenarios/blocked_route.yaml
make summarize RUN=output/runs/<run-id>
```

A run prints its report directory. Read `result.json` for the scenario assertion and mission outcome, `metrics.json` for performance and stop timing, and `robot_poses.csv` for the logical-tick trace. A passing blocked-route assertion reports `mission_completion_success: false`.

For manual ROS commands, use `make shell PROFILE=core`, then start the listener:

```bash
ros2 launch spark_navigation_sim executor_only.launch.py scenario:=scenarios/static_follow.yaml
```

The listener publishes robot TF and route markers and waits for a command. The scenario runner used by `make run` injects the fixture as an upstream ROS message and exits after checking terminal feedback. [Topics and semantics](docs/INTERFACES.md), [Scenario format](docs/SCENARIO_FORMAT.md), [Architecture](docs/ARCHITECTURE.md), [Dependency audit](docs/DEPENDENCIES.md)


## Spark-DSG snapshot acceptance

The graph image builds the mapping pipeline's locked Spark-DSG bindings and
`hydra_msgs`. Tests generate a small Spark-DSG graph using the binding API. To
exercise the real-artifact gate with the default read-only data mount, use
one of the [pipeline examples](data/examples/README.md):

```bash
make build PROFILE=graph
make test-integration PROFILE=graph \
  DSG=/home/spark/data/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

For your own mapping output, set `DATA_DIR` to its host directory and `DSG`
to the file's path inside the container:

```bash
make build PROFILE=graph
DATA_DIR=/absolute/path/to/mapping/output \
  make test-integration PROFILE=graph DSG=/home/spark/data/<run>/upstream/backend/dsg.json
```

Run `make inspect DSG=...` with the same data mount to print the file's SHA-256
and layer counts. Optionally set `WORLD` to a container path for an authored
world with quoted decimal `dsg_node` IDs, and set `LAYER=MESH_PLACES` when those
bindings use mesh places. Validation checks that the IDs are distinct and
connected within the selected layer and that their XY positions agree within
2 cm. The world remains a separate input.

`make graph-publish DSG=... FRAME=hilbert/map` publishes on
`/hilbert/sim/graph`. It periodically sends full, mesh-free snapshots on
`hydra_msgs/msg/DsgUpdate` so volatile subscribers can also receive an update
after joining.


## Author-fork planner acceptance

The planner image uses the locked `JorgeDFR/omniplanner` revision and Fast
Downward. The default acceptance run generates a small Spark-DSG belief graph,
publishes it to the planner, waits for its ready heartbeat, and sends a
`visited-place` PDDL goal. The runner checks that the planner produces a real
FOLLOW sequence, every action succeeds over ROS, and the robot moves a nonzero
distance and reaches the target. Build and run this gate on a Docker host:

```bash
make build PROFILE=planner
make test-integration PROFILE=planner
```

For an external graph, provide a separately authored world that matches its
`MESH_PLACES` IDs and positions. Select a waypoint bound to an uppercase
`P`-category place node. The planner derives the PDDL symbol from that node.

```bash
make run PROFILE=planner DSG=/home/spark/data/examples/your_graph.json \
  WORLD=/home/spark/data/your_world.yaml GOAL_WAYPOINT=your_waypoint
```

Each attempt writes its result and planner log under `output/runs/static_pddl__*/`.
### Generate a world for the bundled office

The offline generator selects a single `MESH_PLACES` edge on the specified
floor. It checks the swept footprint against the embedded mesh and requires
continuous floor support. The generated `world.yaml` and its input checksum,
clearance parameters, and selected node IDs are saved together in
`output/worlds/static_edge__*/`.

```bash
make build PROFILE=planner
make test-mapping-world FLOOR_Z=1.0 \
  DSG=/home/spark/data/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

This runs generation and then the planner, using the generated start and goal.
For export alone, use `make build PROFILE=graph` followed by
`make generate-world DSG=... FLOOR_Z=1.0`. With `WORLD_MODE=idealized`, export
assumes the selected graph edge is traversable and records that assumption in
the provenance. Mesh clearance applies to the reconstructed surfaces and the
configured robot envelope. Missing floor geometry causes the mesh check to
reject the edge. [World-generation details](docs/SCENARIO_FORMAT.md)

