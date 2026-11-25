# Create a scenario

Start from a bundled mission and keep the copy in the same directory so its relative paths continue to work.

```bash
cp scenarios/planning/reach_nearby_waypoint.yaml scenarios/planning/my_office_mission.yaml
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
| `events` | Optional timed obstacles, edge closures, and reopenings. |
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

Set `pddl_goal` to a parenthesized PDDL expression for the bundled `RegionObjectRearrangementDomain_ExplicitState` domain. Use `and` to require several conditions and `not` to negate a condition. For multiline goals, use YAML's folded scalar `>-`. All conjuncts must hold at the end of the plan. Their order in the expression imposes no action sequence.

Use lowercase scene graph symbols. In the table, `p`, `s`, and `t` stand for `MESH_PLACES` waypoints such as `p123`, `o` stands for an `OBJECTS` node such as `o45`, and `r` stands for a `ROOMS` node such as `r6`. Substitute IDs from your graph. Region predicates use the graph's parent links from waypoints to rooms.

### Mission predicates

| Predicate | What it requires |
| --- | --- |
| `(at-place p)` | The robot finishes at waypoint `p`. |
| `(at-object o)` | The robot finishes at the waypoint associated with object `o`. |
| `(in-region r)` | The robot finishes at a waypoint that belongs to region `r`. |
| `(visited-place p)` | The route visits waypoint `p`. |
| `(visited-object o)` | The route visits the waypoint associated with object `o`. |
| `(visited-region r)` | The route visits a waypoint that belongs to region `r`. |
| `(object-in-place o p)` | Object `o` ends at waypoint `p`. A different destination requires a pickup and placement. |
| `(holding o)` | The robot finishes with object `o` in its gripper. |
| `(hand-full)` | The gripper is occupied. Use `(not (hand-full))` to require an empty gripper. |
| `(suspicious o)` | The planner still flags object `o` for inspection. Use `(not (suspicious o))` to clear the flag with a gaze action if it was set. |

Negating a `visited-*` predicate also tells the grounder to exclude the relevant waypoints when building routes. For `visited-object` this is the object's associated waypoint, and for `visited-region` it is the waypoints that belong to the region. Visiting an object is a navigation condition. To require an inspection of a flagged object, use the negated `suspicious` predicate.

### Predicates supplied by the grounder

The domain also defines the predicates below. The default grounder selects which graph symbols to include using the mission predicates above. To refer to a specific symbol in one of these auxiliary predicates, also reference it through a mission predicate.

| Predicate | Meaning |
| --- | --- |
| `(place-in-region p r)` | Waypoint `p` belongs to region `r`. |
| `(connected s t)` | The grounded planner graph records a route segment as `s` to `t`. Navigation can use either direction. |
| `(adjacent p t)` | Waypoint `t` is a directly adjacent stance for interacting with waypoint `p`. |
| `(initial-pick-reachable o t)` | The initial position of object `o` is within grasping reach from stance `t`. |
| `(place-reachable p t)` | The position of waypoint `p` is within manipulation reach from stance `t`. |
| `(placed o)` | A placement action has put down object `o` during the mission. |
| `(unsafe-place p)` | The planner has marked waypoint `p` unsafe due to a suspicious object. Inspection can clear this flag. |

Use robot `hilbert` with the bundled planner. Each world waypoint needs a distinct, quoted decimal `dsg_node` ID for its `MESH_PLACES` node and XY coordinates within 2 cm of that node. Generated worlds supply these bindings.

To override an object's starting position, set `initial_state.objects` with lowercase object IDs and XYZ coordinates in the world frame. Heracles shifts the object and its bounding box before publishing the first snapshot. OmniPlanner associates objects with their nearest waypoints and checks pickup and placement reach from adjacent stances. Each retry reapplies the starting overrides.

## Write a scripted action sequence

In the file named by `actions`, set `schema_version: 1`, a unique `plan_id`, and an ordered `actions` list. Each entry uses `action_type`.

| Action | Fields and constraints |
| --- | --- |
| `FOLLOW` | `path` is a list of XY points in the world frame. Each segment, including the initial move from the robot's current pose, must lie on a route edge. Include the shared waypoint when changing edges. |
| `GAZE` | `robot_point` and `target` are XYZ points in the world frame. Supply `object_id` to record which object was inspected. |
| `PICK` | Supply `robot_point`, `target`, and `object_id`. The gripper must be empty and the target must match the object's position within the world tolerance. |
| `PLACE` | Supply `robot_point`, `target`, and `object_id`. The robot must be holding that object. |

For pick and place, stop within the world tolerance of `robot_point` and keep the target within 0.75 m of the simulated base. Check the final object positions and gripper state in `task_state.json`. [Corridor actions](../examples/action_sequences/corridor_checkpoints.yaml), [Inspection and relocation actions](../examples/action_sequences/inspect_and_relocate.yaml)

## Schedule an obstacle

Run the chair detour to see a barrier close the direct aisle before the robot tries to cross it.

```bash
make run SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml
```

RViz shows the obstacle's orange bounding box and the blocked traversability edges in red. The replacement plan takes the north aisle with the chair already in the gripper. Run [relocate_swivel_chair.yaml](../scenarios/planning/relocate_swivel_chair.yaml) to compare the same start and goal with the aisle open.

Use `add_obstacle` with an `obstacle_id`, an XYZ `center`, and a positive XYZ `size`. The size gives the full dimensions in meters along the map axes. Each traversal edge closes if its 3D segment touches the box after horizontal expansion by the robot's `footprint_radius_m` plus `expansion_m` on each side. The extra margin defaults to zero and must be nonnegative. Align the box's vertical extent with the route elevation. Waypoints without `z` use zero.

```yaml
events:
  - tick: 25
    type: add_obstacle
    obstacle_id: aisle_barrier
    center: {x: -5.1, y: 34.7, z: 1.55}
    size: {x: 0.35, y: 2.3, z: 1.3}
    expansion_m: 0.1
  - tick: 150
    type: remove_obstacle
    obstacle_id: aisle_barrier
```

Use each ID for one active obstacle at a time. Removing an obstacle reopens only the edges clear of other obstacles and explicit closures. For exact control in a scripted test, use `block_edge` or `unblock_edge` with `edge: [P72327, P72325]` or the endpoints of another existing edge. [Scripted corridor closure](../scenarios/validation/corridor_closure.yaml)

Specify positive ticks in ascending order within the time budget. Each tick represents 0.1 seconds of simulated time. Events on the same tick apply in file order before motion.

Both simulator backends enforce these closures at the route level. Heracles continues to publish the semantic graph independently. With `replanning: true`, a traversal that attempts to use a blocked edge reports `blocked_path` and triggers a replacement solve using the current blocked edge list. Schedule the closure before the robot enters the affected edge. If it is already on a blocked edge when the plan fails, the scenario ends with `blocked_while_on_edge`. Check `world_events.jsonl` for the box and affected, newly blocked, and reopened edges, and `compiled_plans.jsonl` for the replacement route.
