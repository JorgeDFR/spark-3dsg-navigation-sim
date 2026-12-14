# Integrate with ROS 2

After building the core image, generate a report for your installation.

```bash
make interfaces
```

Read the discovered topics, executor node info, and installed message definitions under `output/interfaces.*/`. The table below lists the executor topics for the bundled `hilbert` scenarios. Use the report to confirm the live endpoints for your build. Run `make interfaces DIAGNOSTICS=1` to save the executor and planner logs under `output/diagnostics/interfaces/`.

## Send commands to the simulator

Open a core container with `make shell`, then launch the standalone minimalist executor. It uses the scenario's initial state and waits for ROS commands.

```bash
ros2 launch spark_navigation_sim executor_only.launch.py scenario:=scenarios/validation/inspect_and_relocate.yaml
```

Use the same `ROS_DOMAIN_ID` for the executor and your ROS clients.

| Use | Topic | Type |
| --- | --- | --- |
| Send a plan | `/hilbert/nav_executor/action_sequence` | `robot_executor_msgs/msg/ActionSequenceMsg` |
| Collect terminal action results | `/hilbert/nav_executor/action_result` | `robot_executor_msgs/msg/ActionResultMsg` |
| Observe action progress | `/action_done` | `robot_executor_msgs/msg/ActionDoneMsg` |
| Track the robot | `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` |
| Display routes, obstacle boxes, and the robot footprint | `/hilbert/sim/markers` | `visualization_msgs/msg/MarkerArray` |

Set `robot_name` to the scenario's robot and use a fresh `plan_id` for each submission. A new accepted plan preempts the previous plan. Use `hilbert/map` for path and task coordinates in the bundled scenes. [Supported actions and constraints](SCENARIO_FORMAT.md#write-a-scripted-action-sequence)

Subscribe to the result topic with reliable `KEEP_ALL` history to collect bursts of terminal results, including preemptions. Use `plan_id` and the zero-based `action_index` to match results to commands. The robot's TF chain is `hilbert/map` → `hilbert/odom` → `hilbert/base_link`.

## Replay a scene graph

```bash
make graph-publish FRAME=hilbert/map \
  DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

The publisher sends a full `hydra_msgs/msg/DsgUpdate` snapshot on `/hilbert/sim/graph` once per second. The payload omits the mesh. Press **Ctrl+C** to stop replay. Planning scenarios use the Heracles publisher described below.


## Read or update the planning graph

For a PDDL scenario, `make run` starts the Neo4j service and imports the scene into a dedicated Neo4j sidecar before execution. The publisher keeps the mesh-free Spark-DSG in memory and applies current Neo4j object state to each full `hydra_msgs/msg/DsgUpdate` at `HERACLES_PUBLISH_HZ` from `.env` (default 1 Hz). RViz reads the same topic the runner uses to supply the planner. Find `/hilbert/sim/heracles/graph_<run_id>` in the terminal or look up `heracles_topic` and `heracles_run_id` in the attempt’s `run_metadata.json`. Retry restores the initial graph on the same topic. Use one active scene per Bolt port. Normal shutdown removes its records. If a run is interrupted, the next launch replaces stale scene records in the temporary sidecar before loading the new scene.

With a mesh-aware world, startup applies the generated waypoint IDs and edges to the in-memory MeshPlace layer before seeding Neo4j and publishing the first ROS snapshot. The run's `resolved_world.yaml` records the effective navigation and the source graph checksum. Use the original 3DSG with that world to reproduce the topology. [Generate a world from a 3DSG](SCENARIO_FORMAT.md#use-your-own-scene-graph)

By default the runner forwards a single graph snapshot to
`/hilbert/omniplanner_node/dsg_in` and executes one compiled plan. Set
`replanning: true` in a PDDL scenario to forward graph updates and keep the
planner running during execution. The runner stops an invalidated plan and
submits its confirmed progress and current blocked edges. Heracles continues
to publish graph belief from Neo4j. The optional manipulation write-back mode
also reflects successful picks and placements in that stream. A picked object
is retained in Neo4j via `(:Robot)-[:HOLDS]->(:Object)` and omitted from the snapshot until
placement. For replanning, the runner retains that object’s node in the planner input without its former scene links so OmniPlanner can resolve the held symbol. [Configure manipulation write-back](SCENARIO_FORMAT.md#choose-how-manipulation-updates-the-graph)

| Use | Topic | Type |
| --- | --- | --- |
| Send the initial PDDL goal | `/hilbert/omniplanner_node/visit_objects_pddl/pddl_goal` | `omniplanner_msgs/msg/PddlGoalMsg` |
| Observe invalidation or a terminal solve outcome | `/hilbert/omniplanner_node/region_plan_status` | `omniplanner_msgs/msg/RegionPlanStatus` |
| Request a replacement after execution has stopped | `/hilbert/omniplanner_node/replan_request` | `omniplanner_msgs/msg/RegionReplanRequest` |
| Receive initial and replacement plans | `/hilbert/omniplanner_node/compiled_plan_out` | `robot_executor_msgs/msg/ActionSequenceMsg` |

While the session is open, query its object positions from the host.

```bash
docker compose exec heracles-db bash -c 'cypher-shell -u neo4j -p "${NEO4J_AUTH#*/}"'
```

In Cypher Shell, edit an object by its case-sensitive symbol. For a chat session, add `-p spark-chat` to the Docker Compose command.

```cypher
MATCH (o:Object {nodeSymbol: 'O109'})
WITH o, point({x: -5.52, y: 38.42, z: 1.2}) AS target
SET o.bbox_center = point({
  x: o.bbox_center.x + (target.x - o.center.x),
  y: o.bbox_center.y + (target.y - o.center.y),
  z: o.bbox_center.z + (target.z - o.center.z)
}), o.center = target;
```

Position edits affect published graph belief. To apply a position to both the simulator and the planner at startup, use the scenario override. `make clean` stops Neo4j and discards its temporary data. [Scenario object overrides](SCENARIO_FORMAT.md#set-object-starting-positions)

### Edit object planning flags

In the same Cypher Shell session, use the case-sensitive object symbol.

```cypher
MATCH (o:Object {nodeSymbol: 'O121'})
SET o.suspicious = true, o.manipulable = false
RETURN o.nodeSymbol, o.suspicious, o.manipulable;
```

The next graph publication carries the Boolean values in the object’s `object_planning` metadata. Use Cypher `REMOVE` on either property to restore its default. For a one-shot PDDL run, wait for the next snapshot before starting the plan. With `replanning: true`, an edit can invalidate a remaining route or action and trigger a replacement solve. An inspection already confirmed in the current mission stays cleared through replans. Revoking manipulation while the object is held can make the pending placement unsolvable. Saved scenario rules take effect again on retry or a new launch. [Set startup flags by symbol or label](SCENARIO_FORMAT.md#set-object-inspection-and-manipulation-flags)
