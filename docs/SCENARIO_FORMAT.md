# Create a scenario

Use the RViz Scenario Editor to create or edit a scenario visually. To work directly in YAML, start from a bundled mission and keep the copy in the same directory so its relative paths continue to work.

```bash
cp scenarios/planning/reach_nearby_waypoint.yaml scenarios/planning/my_office_mission.yaml
```

Open the copy, set a new `scenario_id`, and edit the starting pose or goal. Then validate and run it.

```bash
make validate SCENARIO=scenarios/planning/my_office_mission.yaml
make run SCENARIO=scenarios/planning/my_office_mission.yaml
```

`make validate` checks the input files and, for planning, the waypoint bindings. Run the mission to check that the planner can solve the goal and that the actions can execute.

## Create and edit scenarios in RViz

Start from a 3DSG under the data mount, or open an existing mission. Run from an X11 or XWayland session. [Install and configure RViz](../README.md#quick-start)

```bash
make edit-scenario DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml
```

1. In **Start**, click **2D Pose Estimate** in the RViz toolbar, then click and drag on the scene to set position and heading. The editor snaps the position to a traversable waypoint. To select a waypoint using its elevation, choose **Pick Start Waypoint**, then **Publish Point** in the toolbar and click the scene. Enter yaw separately. For an exact pose on an edge, enter XY and yaw and choose **Apply Pose**. The panel flags potential overlap with known axis-aligned object boxes.
2. In **Goals**, choose a predicate and search for targets by graph ID. To pick a target in the scene, choose **Pick in View**, then **Publish Point** in the toolbar and click the target. For manipulation, choose **Move object to place** and supply both IDs. Add a clause, then check the PDDL preview. Choose at most one positive robot finish condition. Visits can occur in any order. **Negate** on a visit excludes its waypoints, while negating an object placement requires that the object be absent from that place at the end. **Inspect flagged object** adds a requirement to clear the selected object's suspicion flag.
3. In **Events**, select an existing event or choose **New Event**. For a box, choose **Pick Center in View** and use **Publish Point** to pick a floor location. Enter the box size, clearance, and time. The box and affected edges update as you edit the values. Use the toolbar's **Interact** tool to drag the center. **Apply Event** keeps the edits in the draft. To reopen the area later, add a **Remove obstacle** event with the same ID. New obstacles receive an unused ID automatically. Selecting an event shows the affected edges at that event's time.
4. Enter a scenario name and choose **Save Copy**. The editor writes YAML under `output/scenarios/` and resolves the original graph, world, and action-file paths so they still work after saving. **Save Changes** replaces an opened file in that output directory when its name matches the scenario ID. The YAML is reserialized, so comments and formatting may change.
5. **Open Scenario** loads another YAML in the same RViz session. **Reset Draft** restores the last loaded or saved values. **New Draft** starts an empty PDDL goal and event list from the current graph. Scripted scenarios retain their action-file references. Complex PDDL expressions outside the clause editor are preserved as written.

For a solve-only check of the current PDDL draft, start the editor with `EDITOR_CHECK=1` and choose **Check with Planner**. A successful solve checks the initial planning problem. Run the saved mission to exercise timed obstacles and replanning.

Add `DIAGNOSTICS=1` to `make edit-scenario` to retain editor and planner-check diagnostics under `output/diagnostics/scenario-editor/` when you exit.

```bash
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml EDITOR_CHECK=1
make validate SCENARIO=/home/spark/output/scenarios/my_mission.yaml
make run SCENARIO=/home/spark/output/scenarios/my_mission.yaml
```

Added goals stay marked in lavender across tabs with compact labels such as `visited-place(p123)`. The Goals tab shows the PDDL syntax. Scheduled obstacle boxes stay visible in muted orange, and the blocked edges reflect the current event preview time. The bright box and its **Move obstacle center** handle appear only while editing that box in **Events**.

## Scenario fields

| Field | What to set |
| --- | --- |
| `schema_version` | `1` |
| `scenario_id` | A name beginning with a letter. Use letters, digits, underscores, and hyphens. |
| `dsg` | Path to a saved Spark-DSG JSON snapshot. |
| `world` or `generate_world` | Choose one. Provide a world YAML path or set `generate_world: true`. |
| `initial_state.robot_pose` | Required `{x, y, yaw}` in the world frame, with distances in meters and yaw in radians. Start on a traversable edge, including either endpoint. |
| `initial_state.objects` | Optional `{x, y, z}` positions in world-frame meters, keyed by object ID. These entries add or override positions in the simulated world. PDDL scenarios require each listed ID in the graph’s `OBJECTS` layer. |
| `max_duration_s` | Positive simulation time budget in seconds. Allow time for turning, navigation, and task actions. |
| `actions` or `pddl_goal` | Choose one. Provide an action-sequence YAML path or a parenthesized PDDL goal. |
| `visualization` | `rviz` (default) or `none`. Override with `VISUALIZATION`. |
| `simulator` | `minimalist` (default) or `physics`. Override with `SIMULATOR`. Physics requires `PROFILE=full`. |
| `path_follower` | `waypoint` (default), `bezier`, or `bspline`. Override with `PATH_FOLLOWER`. |
| `smoothness` | Requested smoothing from 0 to 1, inclusive. Use 0 for ordinary waypoint following or 1 for the strongest candidate. The spline default is 0.5. Clearance can reduce the applied strength. Override with `SMOOTHNESS`. |
| `events` | Optional timed obstacle placements and removals. |
| `replanning` | Optional Boolean for PDDL scenarios. Set to `true` to repair an interrupted plan. |
| `manipulation_graph` | Optional for PDDL scenarios. `unchanged` (default) keeps simulated picks and placements in task state. `write_back` also commits them to Heracles. |
| `expected` | Optional expected `terminal_status` (`SUCCESS` or `FAILED`) and `reason`. By default, all actions must succeed. |
| `seed` | Optional nonnegative integer recorded with the run. Defaults to `0`. |

Relative input paths start at the directory containing the scenario YAML. Absolute paths must exist inside the container. Keep custom scenarios under `scenarios/` or refer to them by their absolute path on the data mount.

## Use your own scene graph

To update a saved graph to the Spark-DSG encoding used by the core image, run this from the repository root after `make build`.

```bash
make resave-graph DSG=data/scenes/my_scene.json
```

Use a host path, including an absolute path outside the checkout if needed. The command accepts `.json`, `.bson`, `.sparkdsg`, and extensionless binary graphs that the installed Spark-DSG can load. It verifies the graph's topology and embedded mesh before replacing the original file. If loading fails, check that the file is a readable Spark-DSG snapshot supported by the core image.

Place the graph in the host data directory (`./data` by default). For example, `data/scenes/my_scene.json` is available inside the container as `/home/spark/data/scenes/my_scene.json`. Inspect it and export a world after building the core image.

```bash
make inspect DSG=/home/spark/data/scenes/my_scene.json
make generate-world DSG=/home/spark/data/scenes/my_scene.json
```

The exporter prints the path to `world.yaml` under `output/worlds/dsg__*/` on the host. Open the file to find waypoint coordinates and edges. Copy it into the data directory to reuse it as an input, or set `generate_world: true` in the scenario to derive the world each time. Choose the start pose and route or goal to match the new world.

World generation uses `MESH_PLACES` waypoints and their edges for traversal, and imports `OBJECTS` positions when available. Choose connected waypoints for your mission. Crossing edges in the XY projection connect only at shared waypoints. Each waypoint needs distinct XY coordinates. Traversal is idealized from the route graph. The rendered mesh is for viewing, so review edges for clearance before treating the route as physically feasible.

To author a route by hand, use `navigation.source: explicit_route_graph` and list named waypoints and undirected edges. Split edges at junctions and at any intermediate waypoints. Set `certified_clearance_radius_m` to the free clearance you can guarantee around the route centerlines and endpoints. It must cover the robot's `footprint_radius_m`. Use `<robot>/map` as the world frame. [Small authored world](../tests/fixtures/worlds/task_route.yaml), [Bundled Office world](../data/worlds/office.yaml)

## Configure a chat session

Start from the [Office chat scenario](../scenarios/chat/office.yaml). Set the scene graph, world or `generate_world`, and initial pose as described above. The simulator uses `max_duration_s` for each approved plan. Obstacle events follow the session's simulated clock, which advances during execution.

```bash
make chat SCENARIO=scenarios/chat/my_scene.yaml
```

Set `path_follower` and `smoothness` in the scenario or override them with `PATH_FOLLOWER` and `SMOOTHNESS` when launching chat.

You can also pass an existing mission to use its scene, starting state, and events. Select Gazebo at launch with `SIMULATOR=physics`. The chat interface obtains goals from the conversation, keeps the current robot pose and task state between approved plans, and writes successful manipulation to the session graph. [Launch the chat interface and review plans](../README.md#chat-interface-in-rviz)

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

## Set object starting positions

Set `initial_state.objects` to add or override object positions in the simulated world. Supply all three coordinates in world-frame meters and keep the required `robot_pose` in the same block. For a PDDL scenario, use lowercase IDs from the scene graph’s `OBJECTS` layer.

```yaml
initial_state:
  robot_pose: {x: 0, y: 0, yaw: 0}
  objects:
    o42: {x: 1.5, y: 2.0, z: 0.8}
```

Use a traversable robot pose and object IDs and coordinates from your own scene. For PDDL missions, Heracles moves each overridden object and its bounding box before publishing the first graph. OmniPlanner associates the object with its nearest waypoint and checks whether it can reach the object from an adjacent stance.

Check the effective starting positions in `resolved_world.yaml`. For a planned pickup from the starting location, compare the `PICK` target in the compiled plan with the object's starting position. In RViz, **Semantic scene graph** shows the overrides before **Start simulation**. Toggle off **Scene mesh** if the original scan obscures the shifted markers. **Retry from start** reapplies the overrides.

For a runnable comparison, use the [original chair mission](../scenarios/planning/relocate_swivel_chair.yaml) and the [shifted chair mission](../scenarios/planning/relocate_swivel_chair_shifted.yaml).

## Choose how manipulation updates the graph

Set the top-level `manipulation_graph` field in a PDDL scenario to control how successful picks and placements affect the Heracles graph.

| Value | Effect |
| --- | --- |
| `unchanged` (default) | Picks and placements update simulator task state only. **Plan and task state** shows simulated object motion. **Semantic scene graph** continues to show the graph published by Heracles, including any edits made directly in Neo4j. |
| `write_back` | Picks and placements also update Neo4j. The resulting graph changes appear in **Semantic scene graph**. |

To enable write-back, add the following to the scenario YAML and run the mission as usual.

```yaml
manipulation_graph: write_back
```

In write-back mode, **PICK** removes the object and its incident edges from the published graph. **PLACE** restores the object with the same ID and retains its attributes. The write-back treats the target Z as the support height and translates the object so the lowest point of its bounding box rests at that height. For objects without a valid bounding box, the object position uses the target Z directly. Each original place attachment is reconnected to the nearest node in its original layer (`PLACES` or `MESH_PLACES`) by 3D distance from the placement target. An object that started without a place attachment gains none. If Neo4j cannot commit the change, the attempt reports an error. **Retry from start** restores the initial simulator and graph state before replanning.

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

Use `add_obstacle` with an `obstacle_id`, an XYZ `center`, and a positive XYZ `size`. The size gives the full dimensions in meters along the map axes. Each traversal edge closes if its 3D segment touches the box after horizontal expansion by `expansion_m` on each side. This is the total clearance in meters. Omit it to use the robot's `footprint_radius_m`, or set it to zero to use the exact box dimensions. Route intersection checks allow 0.05 m of vertical clearance above and below the box to account for floor height variation. Waypoints without `z` use zero.

```yaml
events:
  - tick: 25
    type: add_obstacle
    obstacle_id: aisle_barrier
    center: {x: -5.1, y: 34.7, z: 1.55}
    size: {x: 0.35, y: 2.3, z: 1.3}
    expansion_m: 0.4
  - tick: 150
    type: remove_obstacle
    obstacle_id: aisle_barrier
```

Use each ID for one active obstacle at a time. Removing an obstacle reopens only the edges clear of the other active obstacles. [Scripted corridor closure](../scenarios/validation/corridor_closure.yaml)

Specify positive ticks in ascending order within the time budget. Each tick represents 0.1 seconds of simulated time. Events on the same tick apply in file order before motion.

Both simulator backends enforce these closures at the route level. Heracles continues to publish the semantic graph independently. With `replanning: true`, a traversal that attempts to use a blocked edge reports `blocked_path` and triggers a replacement solve using the current blocked edge list. Schedule the closure before the robot enters the affected edge. If it is already on a blocked edge when the plan fails, the scenario ends with `blocked_while_on_edge`. Check `world_events.jsonl` for the box and affected, newly blocked, and reopened edges, and `compiled_plans.jsonl` for the replacement route if one was compiled.
