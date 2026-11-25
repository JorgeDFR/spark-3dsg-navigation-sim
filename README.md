# Spark 3D Scene Graph Navigation Simulator

Run scripted robot missions or plan from a PDDL goal using a saved Spark-DSG scene graph. Watch the robot in RViz or run headlessly and inspect the recorded results.

## Quick start

Use a Linux host with Docker Engine, the Docker Compose plugin, and GNU Make. Build from the repository root. Docker supplies Ubuntu 24.04, ROS 2 Jazzy, OmniPlanner, Heracles with a Neo4j service, and RViz. The core demo runs on CPU and uses the bundled Office scene.

```bash
mkdir -p output
make build
make run VISUALIZATION=none
```

This runs the Office corridor checkpoints mission once and prints its outcome and run directory. To watch the same mission, run `make run` from an X11 or XWayland session and click **Start simulation** in RViz's **Simulation** panel.

RViz stays open for inspection after the attempt. Use **Stop attempt** during a run or **Retry from start** to restore the initial state and run again. A planning scenario computes a fresh plan on retry. Close RViz or press **Ctrl+C** in the terminal to end the session.

## Choose a mission

Set `SCENARIO` to one of the paths below. Add `VISUALIZATION=none` to run it headlessly. The [scenario guide](docs/SCENARIO_FORMAT.md) shows how to use your own graph, route, or goal.

| Demo | Scenario | What to expect |
| --- | --- | --- |
| Office corridor checkpoints | [scenarios/validation/corridor_checkpoints.yaml](scenarios/validation/corridor_checkpoints.yaml) | Follow a scripted route through the Office. |
| Office corridor closure | [scenarios/validation/corridor_closure.yaml](scenarios/validation/corridor_closure.yaml) | A timed edge closure stops the mission with `blocked_path`. |
| Office inspect and relocate | [scenarios/validation/inspect_and_relocate.yaml](scenarios/validation/inspect_and_relocate.yaml) | Inspect targets, move an object, and inspect its new location. |
| Office corner survey | [scenarios/planning/office_corner_survey.yaml](scenarios/planning/office_corner_survey.yaml) | Plan visits to two checkpoints and finish at a third location. |
| Office eastbound checkpoints | [scenarios/planning/office_eastbound_checkpoints.yaml](scenarios/planning/office_eastbound_checkpoints.yaml) | Plan an eastbound mission from a different Office starting point. |
| Courtyard diagonal sweep | [scenarios/planning/courtyard_diagonal_sweep.yaml](scenarios/planning/courtyard_diagonal_sweep.yaml) | Plan a checkpoint mission across the MIT Courtyard. |

```bash
make run SCENARIO=scenarios/planning/office_corner_survey.yaml VISUALIZATION=none
```

Planning runs import the scenario's scene graph into Heracles before sending the PDDL goal. Set `initial_state.objects` to relocate graph objects at startup. [Scenario configuration](docs/SCENARIO_FORMAT.md#set-a-planning-goal) · [ROS topic and database access](docs/INTERFACES.md#read-or-update-the-planning-graph)

## Run with Gazebo

Use the `full` image and select the `physics` simulator. The default `minimalist` simulator uses the world's route graph to move the robot. Gazebo adds an articulated Spot on a flat floor, with walking and arm motion. Pick and place update virtual objects. RViz shows the robot in the scene graph, while Gazebo runs headlessly.

```bash
make build PROFILE=full
make run PROFILE=full SIMULATOR=physics SCENARIO=scenarios/validation/inspect_and_relocate.yaml
```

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
| `world_events.jsonl` | Route closures and reopenings |
| `compiled_plan.json` and `logs/omniplanner.log` | The generated action sequence and the planner log |
| `task_state.json` | Object locations, the held object, and inspected objects for plans with task actions |
| `resolved_*.yaml` and `source_graph.sha256` | Inputs used for the attempt and the scene graph checksum |

The terminal shows total plan time from sending the goal or repair request to
receiving the response. PDDL solver time is the wall time spent running the
Fast Downward workers together. The JSONL file records both in seconds and uses
`null` if the solver did not report a duration.

A scenario can pass with `mission_completion_success: false` when it expects the mission to stop. In the corridor closure demo, `scenario_outcome: PASS` means the robot reported the expected `blocked_path`.

## Configure and troubleshoot

- Set `DISPLAY` and use a readable X11 cookie file. If it lives outside `~/.Xauthority`, export its path as `XAUTHORITY` before running. Use `VISUALIZATION=none` on a machine without a desktop session.
- To customize the scene display, edit the [Hydra viewer profile](config/visualization/hydra_visualizer.yaml) or pass a container path such as `HYDRA_CONFIG=/home/spark/data/my_profile.yaml`. Restart the RViz session to apply edits.
- For custom mounts, copy [`.env.example`](.env.example) to `.env` and set `DATA_DIR` and `OUTPUT_DIR` to existing host directories. Inputs are read-only in the container. Summary commands for a custom output mount use `RUN=/home/spark/output/runs/RUN_ID` with that same mount configured.
- Run Make as your regular user so it can match your UID and GID inside the container. For concurrent runs, assign each run a separate `ROS_DOMAIN_ID`.
- If Neo4j fails to start, check `docker compose logs heracles-db`. Set `HERACLES_BOLT_PORT` in `.env` if the default loopback port 17687 is in use.
- If the image is missing, run `make build` for core or `make build PROFILE=full` for Gazebo. Scenario, world, and viewer settings can be edited between runs without rebuilding.

Run `make help` for the command list. For more information, see the [installation checks](docs/VALIDATION.md), [ROS integration guide](docs/INTERFACES.md), or [upstream sources and licenses](docs/DEPENDENCIES.md).
