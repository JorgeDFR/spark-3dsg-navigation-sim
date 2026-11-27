# Check your installation

Build the core image, then run these commands from the repository root. [Quick start](../README.md#quick-start)

```bash
make check-compose
make smoke
make test
```

- `make check-compose` checks the headless, RViz, and chat interface Compose configurations.
- `make smoke` runs the three scripted Office missions headlessly. The checkpoints and relocation missions expect success. The closure mission expects a `blocked_path` failure.
- `make test` checks the simulator, Docker mounts, and live ROS executor behavior.

## Check the chat interface

`make build-chat` runs the offline terminal checks, including candidate review, planner feedback after a failed turn, and a long Markdown answer in a narrow terminal.

```bash
make test-integration TEST_SUITE=planner
```

The planner suite checks object highlights from a fresh graph snapshot. It also uses a headless chat session to reject a candidate and a stale approval, then checks that only the accepted candidate moves the robot. For the live check, follow the cabinet-and-bench demo. Confirm that RViz draws the bounding box and the route while the robot stays idle. Accept the route and verify the placement result. [Chat interface setup and demo](../README.md#chat-interface-in-rviz)

## Check the RViz Scenario Editor

```bash
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml
```

After the scene appears, select the barrier in **Events**, check that the box appears, and drag its center using **Interact**. Apply the event, give the draft a new name, and save a copy. Open that copy and check that the edited box appears at its new location and the existing goal is preserved. [Scenario Editor controls and file locations](SCENARIO_FORMAT.md#create-and-edit-scenarios-in-rviz)

## Check planning, replay, and physics

```bash
make test-integration
make build PROFILE=full
make test-integration PROFILE=full
```

The core integration suite checks graph replay, Heracles database updates, and planning with the minimalist simulator. The full suite adds Gazebo planning, walking, and manipulation. All suites run headlessly.

Set `TEST_SUITE=graph`, `planner`, or `physics` to run one suite. The physics suite selects the full image. To include a replay check for your own scene graph, place it in the data mount and pass its container path.

```bash
make test-integration TEST_SUITE=graph DSG=/home/spark/data/scenes/my_scene.json
```

Run `make test-integration TEST_SUITE=planner` to exercise the Office planning demos and verify that scenario object overrides reach OmniPlanner. The suite checks that the nearby waypoint route covers more than five edges, the patrol skips excluded waypoints, and the supply box reaches its drop-off. The chair detour exercises both manipulation modes and checks that replanning resumes with the chair still held. The suite also checks Hydra's live semantic and separate mesh topics, object removal and reattachment, and restoration on retry. It captures `DsgUpdate.msg`, `topic-list.txt`, and `topic-info.txt` when checking Heracles graph updates.

Test workspaces live in container scratch. To keep the files for inspection, add `DIAGNOSTICS=1` to `make test` or `make test-integration`. For example:

```bash
make test-integration TEST_SUITE=planner DIAGNOSTICS=1
```

The terminal prints the export path under `output/diagnostics/tests/`. Look in its `results/` subdirectory for the per-test files.

Run `make interfaces` to capture the installed ROS message definitions and live executor and planner topics. [ROS integration](INTERFACES.md)
