# Create a scenario

Start from a bundled mission and keep the copy in the same directory so its relative paths continue to work.

```bash
cp scenarios/planning/office_corner_survey.yaml scenarios/planning/my_office_mission.yaml
```

Open the copy, set a new `scenario_id`, and edit the starting pose or goal. Then validate and run it.

```bash
make validate SCENARIO=scenarios/planning/my_office_mission.yaml
make run SCENARIO=scenarios/planning/my_office_mission.yaml VISUALIZATION=none
```

`make validate` checks the input files and, for planning, the waypoint bindings. Run the mission to check that the planner can solve the goal and that the actions can execute.

## Scenario fields

| Field | What to set |
| --- | --- |
| `schema_version` | `1` |
| `scenario_id` | A name beginning with a letter. Use letters, digits, underscores, and hyphens. |
| `dsg` | Path to a saved Spark-DSG JSON snapshot. |
| `world` or `generate_world` | Choose one. Provide a world YAML path or set `generate_world: true`. |
| `initial_state.robot_pose` | `{x, y, yaw}` in the world frame, with distances in meters and yaw in radians. Start on a traversable edge, including either endpoint. |
| `initial_state.objects` | Optional XYZ positions keyed by object ID. These entries add or override positions in the simulated world. PDDL scenarios require each listed ID in the graph’s `OBJECTS` layer. |
| `max_duration_s` | Positive simulation time budget in seconds. Allow time for turning, navigation, and task actions. |
| `actions` or `pddl_goal` | Choose one. Provide an action-sequence YAML path or a parenthesized PDDL goal. |
| `visualization` | `rviz` (default) or `none`. Override with `VISUALIZATION`. |
| `simulator` | `minimalist` (default) or `physics`. Override with `SIMULATOR`. Physics requires `PROFILE=full`. |
| `events` | Optional timed edge closures and reopenings. |
| `replanning` | Optional Boolean for PDDL scenarios. Set to `true` to repair an interrupted plan. |
| `expected` | Optional expected `terminal_status` (`SUCCESS` or `FAILED`) and `reason`. By default, all actions must succeed. |
| `seed` | Optional nonnegative integer recorded with the run. Defaults to `0`. |

Relative input paths start at the directory containing the scenario YAML. Absolute paths must exist inside the container. Keep custom scenarios under `scenarios/` or refer to them by their absolute path on the data mount.

## Use your own scene graph

Place the graph in the host data directory (`./data` by default). For example, `data/scenes/my_scene.json` is available inside the container as `/home/spark/data/scenes/my_scene.json`. Inspect it and export a world after building the core image.

```bash
make inspect DSG=/home/spark/data/scenes/my_scene.json
make generate-world DSG=/home/spark/data/scenes/my_scene.json
```

The exporter prints the path to `world.yaml` under `output/worlds/dsg__*/` on the host. Open the file to find waypoint coordinates and edges. Copy it into the data directory to reuse it as an input, or set `generate_world: true` in the scenario to derive the world each time. Choose the start pose and route or goal to match the new world.

World generation uses `MESH_PLACES` waypoints and their edges for traversal, and imports `OBJECTS` positions when available. Choose connected waypoints for your mission. Crossing edges in the XY projection connect only at shared waypoints. Each waypoint needs distinct XY coordinates. Traversal is idealized from the route graph. The rendered mesh is for viewing, so review edges for clearance before treating the route as physically feasible.

To author a route by hand, use `navigation.source: explicit_route_graph` and list named waypoints and undirected edges. Split edges at junctions and at any intermediate waypoints. Set `certified_clearance_radius_m` to the free clearance you can guarantee around the route centerlines and endpoints. It must cover the robot's `footprint_radius_m`. Use `<robot>/map` as the world frame. [Small authored world](../tests/fixtures/worlds/task_route.yaml), [Bundled Office world](../data/worlds/office.yaml)

## Set a planning goal

Use lowercase scene graph symbols in PDDL. For example, use `p194613` for the waypoint `P194613`. Use `visited-place` for checkpoints in any order and `at-place` for the final location.

```yaml
pddl_goal: >-
  (and (visited-place p194613)
       (visited-place p194615)
       (at-place p195521))
```

Use robot `hilbert` with the bundled planner. Every waypoint in a planning world must have a distinct, quoted decimal `dsg_node` ID that refers to a `MESH_PLACES` node. Its XY position must match the graph within 2 cm. Generated worlds supply these bindings. [Complete Office planning scenario](../scenarios/planning/office_corner_survey.yaml)

For a PDDL scenario, add positions under the existing `initial_state` mapping alongside `robot_pose`. For example, this moves the Office chair and translates its bounding box before Heracles publishes the first snapshot.

```yaml
objects:
  o109: {x: -5.501186270713806, y: 38.25275684356689, z: 1.3}
```

Use lowercase object IDs such as `o109` and XYZ coordinates in the world frame. OmniPlanner assigns objects to their nearest places from those coordinates. Starting another attempt imports the source graph and applies the same overrides again.

With `RegionObjectRearrangementDomain_ExplicitState`, use `object-in-place` with a destination different from the object's current waypoint to require pickup and placement. Use `(not (suspicious o77))` to require a gaze action when the planner marks `o77` suspicious. Run the [Office inspection and relocation scenario](../scenarios/planning/office_test.yaml) with:

```bash
make run SCENARIO=scenarios/planning/office_test.yaml VISUALIZATION=none
```

On success, `task_state.json` records `o77` as inspected and `o109` at waypoint `P68897`. The planner selects a directly adjacent DSG stance for each pickup and placement and sends separate 3D robot and target points. The executor checks both points against the simulated pose and its 0.75 m reach.

## Write a scripted action sequence

In the file named by `actions`, set `schema_version: 1`, a unique `plan_id`, and an ordered `actions` list. Each entry uses `action_type`.

| Action | Fields and constraints |
| --- | --- |
| `FOLLOW` | `path` is a list of XY points in the world frame. Each segment, including the initial move from the robot's current pose, must lie on a route edge. Include the shared waypoint when changing edges. |
| `GAZE` | `robot_point` and `target` are XYZ points in the world frame. Supply `object_id` to record which object was inspected. |
| `PICK` | Supply `robot_point`, `target`, and `object_id`. The gripper must be empty and the target must match the object's position within the world tolerance. |
| `PLACE` | Supply `robot_point`, `target`, and `object_id`. The robot must be holding that object. |

For pick and place, stop within the world tolerance of `robot_point` and keep the target within 0.75 m of the simulated base. Check the final object positions and gripper state in `task_state.json`. [Corridor actions](../examples/action_sequences/corridor_checkpoints.yaml), [Inspection and relocation actions](../examples/action_sequences/inspect_and_relocate.yaml)

## Schedule a route closure

Use `block_edge` or `unblock_edge` with the two endpoint names of an existing edge. Specify positive ticks in ascending order within the time budget. One tick represents 0.1 seconds of simulated time. Events on the same tick apply in file order before motion.

```yaml
events:
  - tick: 55
    type: block_edge
    edge: [P72327, P72325]
expected:
  terminal_status: FAILED
  reason: blocked_path
```

A closure takes effect even if the robot is already on the edge. It changes simulated traversal. The graph published by Heracles reflects the database. With `replanning: true`, a failed traversal triggers a replacement solve using the current blocked edge list, and `compiled_plans.jsonl` records each plan. Schedule the closure before the robot enters the edge to test a detour. If the robot is already on a blocked edge, the scenario ends with `blocked_while_on_edge`. [Complete corridor closure scenario](../scenarios/validation/corridor_closure.yaml)
