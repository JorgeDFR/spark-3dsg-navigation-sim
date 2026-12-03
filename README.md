# Spark 3D Scene Graph Navigation Simulator

Run scripted robot missions, plan from a PDDL goal, or give instructions in a chat interface using a saved Spark-DSG scene graph. Watch the robot in RViz or run headlessly and inspect the recorded results.

## Quick start

Use a Linux host with Docker Engine, the Docker Compose plugin, and GNU Make. Build from the repository root. Docker supplies Ubuntu 24.04, ROS 2 Jazzy, OmniPlanner, Heracles with a Neo4j service, and RViz. The core demo runs on CPU and uses the bundled Office scene.

```bash
make build
```

```bash
make run
```

Run `make run` from an X11 or XWayland session and click **Start simulation** in RViz's **Simulation** panel. The terminal prints the outcome and run directory. Use `make run VISUALIZATION=none` for a headless run.

RViz stays open for inspection after the attempt. **Stop attempt** ends the current run and records a `STOPPED` outcome. **Retry from start** restores the initial state and runs again. A planning scenario computes a fresh plan on retry. Close RViz or press **Ctrl+C** in the terminal to end the session.

## Choose a mission

Set `SCENARIO` to one of the paths below. Add `VISUALIZATION=none` to run it headlessly. The [scenario guide](docs/SCENARIO_FORMAT.md) shows how to use your own graph, route, or goal.

| Demo | Scenario | What to expect |
| --- | --- | --- |
| Corridor checkpoints | [corridor_checkpoints.yaml](scenarios/validation/corridor_checkpoints.yaml) | Follow a scripted Office route. |
| North-to-south patrol | [patrol_north_to_south.yaml](scenarios/planning/patrol_north_to_south.yaml) | Visit a checkpoint in the central passage, then reach the south end. |
| Relocate a swivel chair | [relocate_swivel_chair.yaml](scenarios/planning/relocate_swivel_chair.yaml) | Approach from the open north aisle, pick up the chair, and stage it by the cabinets. |
| Relocate a shifted swivel chair | [relocate_swivel_chair_shifted.yaml](scenarios/planning/relocate_swivel_chair_shifted.yaml) | Repeat the chair mission with a different starting position for the chair. |
| Deliver a supply box | [deliver_supply_box.yaml](scenarios/planning/deliver_supply_box.yaml) | Follow the route, inspect the box, pick it up, and set it down by the far-east desk. |
| Detour while carrying a chair | [detour_with_swivel_chair.yaml](scenarios/planning/detour_with_swivel_chair.yaml) | A timed barrier closes the direct aisle. RViz shows its orange box and the blocked edges in red as the robot replans around it. |

Browse all [Office planning scenarios](scenarios/planning/) and [scripted validation scenarios](scenarios/validation/).

To add a timed barrier to your own mission, see [Schedule an obstacle](docs/SCENARIO_FORMAT.md#schedule-an-obstacle).

```bash
make run SCENARIO=scenarios/planning/deliver_supply_box.yaml
```

Planning runs import the scene graph into Heracles before **Ready to start**. RViz and the planner use that published graph. Set `initial_state.objects` to change starting locations or enable `manipulation_graph: write_back` to reflect successful picks and placements in the graph. [Set object starting positions](docs/SCENARIO_FORMAT.md#set-object-starting-positions) · [Configure manipulation write-back](docs/SCENARIO_FORMAT.md#choose-how-manipulation-updates-the-graph)

## Chat Interface in RViz

Set `OPENROUTER_API_KEY` in your shell, or copy [`.env.example`](.env.example) to `.env` if you do not have one and set the key there.

```bash
export OPENROUTER_API_KEY='<your OpenRouter API key>'
```

Then run in the terminal.

```bash
make build-chat
```

```bash
make chat
```

Optional custom scene and agent settings:

```bash
make chat SCENARIO=scenarios/chat/my_scene.yaml CHAT_AGENT_CONFIG=config/my-chat/agent_config.yaml
```

The defaults are [the Office scene](scenarios/chat/office.yaml) and [the chat agent configuration](config/chat/agent_config.yaml), which uses `deepseek/deepseek-v4.1-flash-1017`. To customize the model or tools, copy the `config/chat/` directory and edit the YAML. The agent locates its prompt relative to the agent file, and the prompt locates its descriptions relative to the prompt file. Restart the session to apply edits.

Once the default Office scene opens in RViz, enter these prompts in the same chat session.

| Enter in the chat | What to expect |
| --- | --- |
| `How many objects are in the scene?` | The scene graph contains 215 objects. |
| `How many of each kind?` | A table lists counts for 27 object classes. |
| `Highlight the cabinet that is in front of the robot.` | RViz outlines the cabinet directly ahead. |
| `Pick up that cabinet and place it close to the bench on its left side.` | The agent may ask which bench and what “left side” refers to. |
| `The one closest to the cabinet. When I said left side I meant left side of the cabinet.` | The planner previews a route to pick up the cabinet and place it near the bench. |
| `/accept` | After you review the route in RViz, the robot executes it. The terminal reports the placement result. |

Review each candidate in RViz before accepting it. The robot stays at its current pose while you review. If execution stops on a blocked path, ask for another plan and review the new candidate. Successful picks and placements update the session's graph. Your prompts and returned graph context are sent to the model provider configured for the session.

Scene answers use Markdown and stay in terminal scrollback. A review panel shows candidate actions and approval commands. If planning produces no candidate, the terminal shows the planner's result for the attempted goal. Solver timings are saved in `planning_timings.jsonl` in the session's results directory.

Enter `/quit` or close RViz to finish. The terminal prints the session's results directory. Run `make clean-chat` to stop its Neo4j sidecar.

## Create and edit scenarios in RViz

Rebuild the core image to install the Scenario Editor, then start from a saved scene or open an existing scenario.

```bash
make build
```

```bash
make edit-scenario DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

Or edit an existing mission:

```bash
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml
```

Set the start pose, compose a goal, and preview timed obstacles in the **Scenario Editor** panel. Name the mission and choose **Save Copy** to write it under `output/scenarios/`. [Scenario Editor workflow](docs/SCENARIO_FORMAT.md#create-and-edit-scenarios-in-rviz)

## Run with Gazebo

Use the `full` image and select the `physics` simulator. The default `minimalist` simulator uses the world's route graph to move the robot. Gazebo adds an articulated Spot on a flat floor, with walking and arm motion. Pick and place update virtual objects. RViz shows the robot in the scene graph, while Gazebo runs headlessly.

```bash
make build PROFILE=full
```

```bash
make run PROFILE=full SIMULATOR=physics SCENARIO=scenarios/validation/inspect_and_relocate.yaml
```

Spot uses CHAMP for walking. During low picks and placements, it crouches before reaching. After picking, it returns upright with the gripper raised, and RViz shows the virtual object at the gripper. See the [headless Spot checks](docs/VALIDATION.md#check-spot-walking-and-manipulation).

Use the [short motion scenarios](docs/VALIDATION.md#run-a-short-motion-scenario) to watch Spot turn in place or carry an object between stations at two reach heights.

Try the [optional spline follower](docs/VALIDATION.md#compare-waypoint-and-spline-following) on a longer route with `PATH_FOLLOWER=bezier SMOOTHNESS=0.5`.

Spot's [physics speed limits](config/physics/spot.yaml) apply to all Gazebo followers. Use [a separate limits file](docs/VALIDATION.md#test-higher-physics-speeds) to compare speeds on the same scenario.

Both backends accept the same scenario files. The `VISUALIZATION` and `SIMULATOR` command-line settings override the YAML for a single run.

## Read results

Each attempt gets a directory under `output/runs/`. Use the directory printed in the terminal, replacing `RUN_ID` with its name.

```bash
make summarize RUN=output/runs/RUN_ID
```

| File | What to look for |
| --- | --- |
| `result.json` | Scenario outcome, mission completion, and the terminal reason |
| `metrics.json` | Distance traveled, simulated and wall-clock time, and action totals |
| `planning_timings.jsonl` | One record per PDDL plan request, including replacements |
| `executed_actions.jsonl` and `robot_poses.csv` | Per-action results and the robot's trajectory |
| `world_events.jsonl` | Obstacle boxes, route closures, and reopenings when events occur |
| `compiled_plan.json` or `compiled_plans.jsonl` | The compiled PDDL action sequence or the history if a replacement plan was compiled |
| `task_state.json` | Object locations, the held object, and inspected objects for plans with task actions |
| `resolved_*.yaml` and `run_metadata.json` | Effective inputs and settings, scene graph path and checksum, and upstream revisions |
| `gazebo/feedback.json` | Odometry and joint feedback for physics runs |

The terminal shows total plan time from sending the goal or repair request to
receiving the response. PDDL solver time is the wall time spent running the
Fast Downward workers together. The JSONL file records both in seconds and uses
`null` if the solver did not report a duration.

Use `make run DIAGNOSTICS=1` to retain ROS subprocess logs, plan submission
events, and generated Gazebo or RViz configuration under `output/diagnostics/`.
The runner prints the export path. By default, those files and runtime caches
live in container scratch. On a run error, look for the terminal reason and
recent component log lines.

A scenario can pass with `mission_completion_success: false` when it expects the mission to stop. In the corridor closure demo, `scenario_outcome: PASS` means the robot reported the expected `blocked_path`.

## Configure and troubleshoot

- Set `DISPLAY` and use a readable X11 cookie file. If it lives outside `~/.Xauthority`, export its path as `XAUTHORITY` before running. Use `VISUALIZATION=none` on a machine without a desktop session.
- To customize the scene display, edit the [Hydra viewer profile](config/visualization/hydra_visualizer.yaml) or pass a container path such as `HYDRA_CONFIG=/home/spark/data/my_profile.yaml`. Restart the RViz session to apply edits.
- For custom mounts, copy [`.env.example`](.env.example) to `.env` and set `DATA_DIR` and `OUTPUT_DIR` to existing host directories. Inputs are read-only in the container. Summary commands for a custom output mount use `RUN=/home/spark/output/runs/RUN_ID` with that same mount configured.
- Run Make as your regular user so it can match your UID and GID inside the container. For concurrent runs, assign each run a separate `ROS_DOMAIN_ID`.
- If Neo4j fails to start, check `docker compose logs heracles-db`. Set `HERACLES_BOLT_PORT` in `.env` if the default loopback port 17687 is in use.
- If the image is missing, run `make build` for core or `make build PROFILE=full` for Gazebo. Scenario, world, and viewer settings can be edited between runs without rebuilding.

Run `make help` for the command list. For more information, see the [installation checks](docs/VALIDATION.md), [ROS integration guide](docs/INTERFACES.md), or [upstream sources and licenses](docs/DEPENDENCIES.md).
