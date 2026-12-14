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
make edit-scenario SCENARIO=scenarios/chat/office.yaml
```

| Tab | What to do |
| --- | --- |
| **World** | Use **World YAML** to load an authored world, **Mesh-aware generation** to use the embedded mesh and footprint, or **Legacy generation** to export the original navigation. Set an optional footprint radius for generation and choose **Apply World** to see the route and waypoint counts. If the current start is off the new route, the editor snaps it to the nearest connected waypoint. Review goals that use waypoints removed by generation. |
| **Start** | Use **2D Pose Estimate** in the RViz toolbar. Click and drag to set position and heading, or choose **Pick Start Waypoint** and click using **Publish Point** to select a waypoint by elevation. For an exact pose on an edge, enter XY and yaw and choose **Apply Pose**. The editor warns about potential overlap with object boxes. |
| **Objects** | Search by label or object symbol, or use **Pick in View** and **Publish Point**. Edit starting XYZ or use **Pick Position in View** and **Publish Point**, then choose **Apply Position**. **Clear Override** restores the world's position. The panel shows the object's effective flags. For PDDL and chat drafts, choose a label or symbol and set each flag to **Yes**, **No**, or **Inherit**, then choose **Apply Rule**. Symbol rules override label rules per flag. **Clear Rule** removes the selected rule. |
| **Goals** | Choose a predicate and search by graph ID, or use **Pick in View** with **Publish Point**. **Inspect flagged object** only offers objects whose effective **Suspicious** flag is on. The editor warns when a saved inspection is already satisfied or a goal requires moving a non-manipulable object. Choose at most one positive finish condition. Visits can occur in any order. **Negate** on a visit excludes its waypoints. Negating an object placement requires the object to be absent from the place at the end. |
| **Events** | Select an event or choose **New Event**. Use **Pick Center in View** and **Publish Point** to pick a floor location, or drag an existing box using **Interact**. Enter the size, clearance, and time, then choose **Apply Event**. The route preview shows the blocked edges at the selected time. Use **Remove obstacle** with the same ID to reopen the area later. |
| **Run** | Set the name, duration, simulator, and path follower. Bézier and B-spline followers accept optional smoothness. PDDL drafts also expose replanning and manipulation write-back to Heracles. Launch saved physics missions with the full profile. |

**Save Copy** writes YAML under `output/scenarios/` and keeps input paths resolvable. **Save Changes** replaces an opened file in that directory when its filename matches the scenario name. YAML comments and formatting may change. Use **Open Scenario** to switch files and **Reset Draft** to restore the last opened or saved values. **New Draft** uses the current graph and starts with an empty goal and event list. The editor preserves scripted action files and complex PDDL expressions. Chat goals are entered at runtime.

Use `WORLD_MODE=legacy` with `DSG` if the graph has no embedded mesh. New graph-based drafts also accept `FOOTPRINT_RADIUS_M` and `EDITOR_CHAT=1`.

For a solve-only check, start the editor with `EDITOR_CHECK=1` and choose **Check with Planner**. When the planner returns a plan, **Goals** lists its actions and RViz shows its route and inspection sightlines. Run the saved mission to exercise timed obstacles and replanning.

Add `DIAGNOSTICS=1` to `make edit-scenario` to retain editor and planner-check diagnostics under `output/diagnostics/scenario-editor/` when you exit.

```bash
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml EDITOR_CHECK=1
make validate SCENARIO=/home/spark/output/scenarios/my_mission.yaml
make run SCENARIO=/home/spark/output/scenarios/my_mission.yaml
make chat SCENARIO=output/scenarios/my_chat_scene.yaml
```

For a physics chat session, pass `SIMULATOR=physics` to `make chat` and use the physics chat image.

Added goals stay marked in lavender across tabs with compact labels such as `visited-place(p123)`. The Goals tab shows the PDDL syntax. Scheduled obstacle boxes stay visible in muted orange, and the blocked edges reflect the current event preview time. The bright box and its **Move obstacle center** handle appear only while editing that box in **Events**.

## Scenario fields

| Field | What to set |
| --- | --- |
| `schema_version` | `1` |
| `scenario_id` | A name beginning with a letter. Use letters, digits, underscores, and hyphens. |
| `dsg` | Path to a saved Spark-DSG JSON snapshot. |
| `world` or `generate_world` | Choose one. Provide a world YAML path or set `generate_world: true` to run mesh-aware generation. |
| `world_generation` | Options for `generate_world: true`. Set `mode: legacy` for direct export or `footprint_radius_m` to change the generated robot radius. |
| `initial_state.robot_pose` | Required `{x, y, yaw}` in the world frame, with distances in meters and yaw in radians. Start on a traversable edge, including either endpoint. |
| `initial_state.object_positions` | Optional `{x, y, z}` positions in world-frame meters, keyed by object ID. These entries add or override positions in the simulated world. PDDL and chat scenarios require each listed ID in the graph’s `OBJECTS` layer. |
| `initial_state.object_interaction_flags` | Optional rules for `suspicious` and `manipulable` in PDDL and chat scenarios. Rules select objects by semantic label or by node symbol. |
| `max_duration_s` | Positive simulation time budget in seconds. Allow time for turning, navigation, and task actions. |
| `actions` or `pddl_goal` | Provide an action-sequence YAML path or a parenthesized PDDL goal. Omit both for a chat draft. |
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

## Edit object boxes and add objects in RViz

Run the graph editor with the core image and pass the scene's container path as `DSG`. [RViz setup](../README.md#quick-start)

```bash
make edit-dsg DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
make edit-dsg DSG=/home/spark/data/scenes/my_scene.json
```

1. Find the object by its label and node symbol, such as `chair [O121]`. Zoom in to separate nearby labels, or toggle **Object labels and IDs** in the Displays pane. Use **Interact** and click an object's dot to select it. Objects in the same spot have staggered dots so you can select a duplicate.
2. Drag a square handle to move that face along its axis. The opposite face stays fixed. Drag the arrows above the box to move the whole box, or drag the ring to rotate it around the vertical axis. If the mesh hides a handle, orbit the view or temporarily turn off **Scene mesh** in the Displays pane.
3. To add an object, choose **Publish Point** in the RViz toolbar and click a visible surface where you want its center. The editor places an unlabeled 0.5 m cube at the clicked point and selects it. Drag the handles to fit the box, then assign a label.
4. Right-click the selected object's yellow dot. Choose **Set label** to pick a class from the graph's label space or choose **Unlabeled**. Choose **Delete object** to remove the object and its incident edges from the edited graph. **Undo last edit** also restores a deleted object.
5. Right-click a dot and choose **Save graph copy**. If you delete the last object, use the **Graph actions** marker in its place to save or undo. Look for `Saved graph to` in the terminal for the full path. Each session writes one JSON file under `output/dsg-editor/`, and later saves in that session update the same copy. Save again to persist an undo.

Changing an object's label preserves its box dimensions. An object without a valid box has a dot and label at its stored position, where you can relabel or delete it.

The saved copy retains the original mesh, object positions for existing objects, and navigation edges. New objects use their final box centers as positions and attach to the nearest `PLACES` node, or the nearest `MESH_PLACES` node if the graph has no usable `PLACES`.

To open a saved copy again, pass its printed `/home/spark/output/dsg-editor/` path as `DSG`. To use it in a mission, set the mission's `dsg` to that path.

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

The exporter prints a `world.yaml` path under `output/worlds/dsg__*/` on the host. To reuse it, copy the YAML into the data directory and reference it as the scenario's `world` alongside the original `dsg`. Alternatively, set `generate_world: true` to derive the world when the scenario loads. Choose a start pose and goals on the generated route graph.

The default mesh-aware export uses an embedded triangle mesh and the dominant floor near the input MeshPlaces. It checks floor support and a **0.30 m** robot radius on a **5 cm** collision grid. Unknown floor blocks the route centerline. Only mesh geometry receives the radius buffer. The exporter prunes unsafe edges and searches for missing doorway and corridor connections. It keeps existing waypoint IDs where possible and creates new ones where a connector needs a turn. In the simulator, navigation follows straight segments for these worlds because the mesh check certifies their centerlines.

Use the direct export for a mesh-free graph, an uneven or multilevel scene that needs a different floor model, or a scenario that relies on the original topology. It copies `MESH_PLACES` and their edges with idealized traversal. Both modes import `OBJECTS` positions when available.

```bash
make generate-world DSG=/home/spark/data/scenes/my_scene.json WORLD_MODE=legacy
```

For on-load generation, the equivalent is `generate_world: true` with `world_generation: {mode: legacy}`. To try another footprint with the mesh-aware mode, set `FOOTPRINT_RADIUS_M` on the export command or `world_generation: {footprint_radius_m: 0.25}` in a scenario.

Review the generated routes in RViz around doors, glass, and scan gaps. A missing obstacle surface may need an authored obstacle. If the scene no longer matches an exported world's source checksum, regenerate the world. Crossing edges in the XY projection connect only at shared waypoints.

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
| `(unsafe-place p)` | The planner blocks entry to waypoint `p` until the suspicious objects there have been inspected. |
| `(manipulable o)` | Object `o` is eligible for pick and place actions when their other preconditions are met. |

Use robot `hilbert` with the bundled planner. Each world waypoint needs a distinct, quoted decimal `dsg_node` ID for its `MESH_PLACES` node and XY coordinates within 2 cm of that node. Generated worlds supply these bindings.

## Set object starting positions

Set `initial_state.object_positions` to add or override object positions in the simulated world. Supply all three coordinates in world-frame meters and keep the required `robot_pose` in the same block. For PDDL and chat scenarios, use lowercase IDs from the scene graph’s `OBJECTS` layer.

```yaml
initial_state:
  robot_pose: {x: 0, y: 0, yaw: 0}
  object_positions:
    o42: {x: 1.5, y: 2.0, z: 0.8}
```

Use a traversable robot pose and object IDs and coordinates from your own scene. For PDDL missions, Heracles moves each overridden object and its bounding box before publishing the first graph. OmniPlanner associates the object with its nearest waypoint and checks whether it can reach the object from an adjacent stance.

Check the effective starting positions in `resolved_world.yaml`. For a planned pickup from the starting location, compare the `PICK` target in the compiled plan with the object's starting position. In RViz, **Semantic scene graph** shows the overrides before **Start simulation**. Toggle off **Scene mesh** if the original scan obscures the shifted markers. **Retry from start** reapplies the overrides.

The [chair mission](../scenarios/planning/relocate_swivel_chair.yaml) picks up desk chair `o165` at its saved position. The [shifted chair mission](../scenarios/planning/relocate_swivel_chair_shifted.yaml) starts the same chair farther up the aisle.

## Set object inspection and manipulation flags

Add `object_interaction_flags` under the existing `initial_state`, alongside `robot_pose`. Use `type: label` and the exact label name from the graph’s `OBJECTS` label space to match a class. Use `type: symbol` and a lowercase object ID to match one object.

```yaml
  object_interaction_flags:
    - type: label
      match: door
      flags: {suspicious: true, manipulable: false}
    - type: symbol
      match: o580
      flags: {suspicious: false}
```

Symbol rules override label rules per flag, regardless of YAML order. Here `o580` starts clear and inherits `manipulable: false` from the door rule. Each `type` and `match` pair can appear once.

Run `make chat` to try the bundled Office rule, which marks all doors suspicious and ineligible for pick and place. For a PDDL example, run `make run SCENARIO=scenarios/planning/relocate_swivel_chair.yaml`. Its symbol rule requires inspection of chair `o165` before pickup.

Unset flags use the planner defaults. Semantic labels 0–40 start clear and other labels start suspicious. Objects are eligible for pick and place subject to reach and stance checks. Successful inspection clears an object for the current plan and its replans. Each launch and retry reapplies the scenario rules. [Edit flags in Neo4j during a session](INTERFACES.md#edit-object-planning-flags)

Saved scenarios using `initial_state.objects` or the symbol-keyed `initial_state.object_planning` mapping still load. Use `object_positions` and `object_interaction_flags` in new scenarios.

## Choose how manipulation updates the graph

Set the top-level `manipulation_graph` field in a PDDL scenario to control how successful picks and placements affect the Heracles graph.

| Value | Effect |
| --- | --- |
| `unchanged` (default) | Picks and placements update simulator task state only. **Plan and task state** shows simulated object motion. **Semantic scene graph** continues to show the graph published by Heracles, including any edits made directly in Neo4j. |
| `write_back` | Picks and placements also update Neo4j. The resulting graph changes appear in **Semantic scene graph**. |

The three bundled chair missions enable write-back. In RViz, find `O(165)` in **Semantic scene graph** and toggle off **Scene mesh** to see its box disappear at pickup and reappear at drop-off. **Plan and task state** shows the carried object during movement.

To enable write-back in another PDDL mission, add the following to the scenario YAML and run it as usual.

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

RViz shows the obstacle's orange bounding box and the blocked traversability edges in red. The replacement plan takes the north aisle with the chair already in the gripper. Run the [chair relocation mission](../scenarios/planning/relocate_swivel_chair.yaml) for the same pickup with an open aisle and a nearer drop-off.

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
