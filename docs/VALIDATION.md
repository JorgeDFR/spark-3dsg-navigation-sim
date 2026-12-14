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

The planner suite checks object highlights from a fresh graph snapshot. Its headless chat test rejects a candidate and a stale approval, then executes two approved plans in the same session. To run that test with Gazebo as well, build the full image and rerun the planner suite.

```bash
make build PROFILE=full
make test-integration PROFILE=full TEST_SUITE=planner
```

For the live check, follow the cabinet-and-bench demo. Confirm that RViz draws the bounding box and route while the robot stays idle. In a physics session, try approving a pickup and a placement in separate turns to see Spot carry the virtual object between plans. After closing chat, look for `gazebo/feedback.json` in the printed run directory. [Chat interface setup and demo](../README.md#chat-interface-in-rviz)

## Check the RViz graph editor

```bash
make test-integration TEST_SUITE=graph
make edit-dsg DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

The headless suite checks point placement, published object labels and IDs, resizing, relabeling, deletion, undo, and saving with the source mesh. In RViz, use **Publish Point** to place an object on a visible surface. Confirm that an unlabeled cube is centered at the clicked point, then change its label. Delete the object, undo the deletion, and save from its context menu. Reopen the saved copy to check the new object and original mesh. [Graph editor controls](SCENARIO_FORMAT.md#edit-object-boxes-and-add-objects-in-rviz)

## Check the RViz Scenario Editor

```bash
make edit-scenario SCENARIO=scenarios/planning/detour_with_swivel_chair.yaml
make edit-scenario SCENARIO=scenarios/chat/office.yaml
```

After the scene appears, select the barrier in **Events**, check that the box appears, and drag its center using **Interact**. Apply the event, give the draft a new name, and save a copy. Open that copy and check that the edited box appears at its new location and the existing goal is preserved. [Scenario Editor controls and file locations](SCENARIO_FORMAT.md#create-and-edit-scenarios-in-rviz)

In the Office chat draft, select a door in **Objects** and confirm that it starts suspicious and non-manipulable. Add a symbol rule that clears suspicion for that door. Confirm that another door retains the original flag. In **World**, apply **Legacy generation**, then apply **Mesh-aware generation** and verify that the displayed route and waypoint counts change. Save a copy and reopen it to verify the rule and world source.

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

Run `make test-integration TEST_SUITE=planner` to exercise the Office planning demos and verify that scenario object overrides reach OmniPlanner. The suite checks that the nearby waypoint route covers more than five edges, the patrol skips excluded waypoints, and the supply box reaches its drop-off. The chair detour exercises both manipulation modes and checks that replanning resumes with the chair still held. The suite also checks that a suspicion flag changes the plan, that database edits reach the snapshot even for held objects, and that retry restores starting values. It captures `DsgUpdate.msg`, `topic-list.txt`, and `topic-info.txt` when checking the live Heracles graph and Hydra's separate semantic and mesh topics.

Test workspaces live in container scratch. To keep the files for inspection, add `DIAGNOSTICS=1` to `make test` or `make test-integration`. For example:

```bash
make test-integration TEST_SUITE=planner DIAGNOSTICS=1
```

The terminal prints the export path under `output/diagnostics/tests/`. Look in its `results/` subdirectory for the per-test files.

Run `make interfaces` to capture the installed ROS message definitions and live executor and planner topics. [ROS integration](INTERFACES.md)

## Check Spot walking and manipulation

```bash
make build PROFILE=full
make test-integration TEST_SUITE=physics DIAGNOSTICS=1
```

The physics suite checks measured CHAMP leg motion, waypoint arrival, route closures, and Spot arm and gripper movement. The relocation mission also checks that the body lowers before picking and placing, returns upright after each, and reaches a raised carry pose after picking.

The closure mission passes when the executor reports `blocked_path` and preempts the remaining action. During cleanup, ROS launch may report Gazebo exit code `-2` after sending SIGINT. Use the test summary and `result.json` to check the outcome.

In the exported diagnostics, check `gazebo/feedback.json` for joint ranges and measured body and gripper heights at the manipulation milestones. If the runner reports `No module named 'spark_champ'`, rebuild the full image.

## Run a short motion scenario

```bash
make run PROFILE=full SIMULATOR=physics SCENARIO=scenarios/validation/walk_and_turn.yaml
```

Set `SCENARIO` to the path of the motion you want to test, then click **Start simulation** in RViz.

| Scenario | Expected motion |
| --- | --- |
| [`walk_and_turn.yaml`](../scenarios/validation/walk_and_turn.yaml) | Walk 1 m east, turn north in place, walk 1 m north, then turn west in place. |
| [`carry_low.yaml`](../scenarios/validation/carry_low.yaml) | Crouch to pick the object in the floor-level, rise into the carry pose, walk 1 m to the drop station, then crouch to place. |
| [`carry_elevated.yaml`](../scenarios/validation/carry_elevated.yaml) | Pick and place at 0.48 m from an upright stance, with the same 1 m carry leg. |

Add `VISUALIZATION=none` for a headless run. In either backend, `result.json` should report `PASS`. In Gazebo, use `robot_poses.csv` to check the turns and `gazebo/feedback.json` to check crouch and carry height. Both parcels are virtual. The elevated test sets the target height directly.

## Compare waypoint and spline following

Run the same loop in minimalist with each follower.

```bash
make run SCENARIO=scenarios/validation/spline_loop.yaml PATH_FOLLOWER=waypoint
make run SCENARIO=scenarios/validation/spline_loop.yaml PATH_FOLLOWER=bezier SMOOTHNESS=0.5
make run SCENARIO=scenarios/validation/spline_loop.yaml PATH_FOLLOWER=bspline SMOOTHNESS=1.0
```

Add `PROFILE=full SIMULATOR=physics` to repeat the runs in Gazebo.

The loop has nine points in one `FOLLOW` action. **Bézier** rounds each eligible group of three consecutive waypoints. The two neighboring segment midpoints are fixed endpoints, and higher values move the inner controls away from the original corner toward those endpoints. **B-spline** fits one clamped cubic through the action's range. Increasing strength moves its control polygon from an interpolating fit toward the input waypoint polygon. Both modes preserve the action's exact goal and final settling. `SMOOTHNESS=0` uses ordinary waypoint following.

Compare elapsed simulation time in `metrics.json` and trajectories in `robot_poses.csv`. The RViz **Plan and task state** display draws the selected reference and updates the active line as the robot advances. In Gazebo, `spline_turns_completed` in `gazebo/feedback.json` records individual Bézier turns or one completed B-spline per action.

## Test higher physics speeds

```bash
cp config/physics/spot.yaml config/physics/spot-fast.yaml
```

In the copy, set `max_linear_speed_mps` and `max_angular_speed_radps` to the positive finite values you want to test. Run the same scenario with and without the override.

```bash
make run PROFILE=full SIMULATOR=physics SCENARIO=scenarios/validation/spline_loop.yaml VISUALIZATION=none
make run PROFILE=full SIMULATOR=physics SCENARIO=scenarios/validation/spline_loop.yaml VISUALIZATION=none \
  PHYSICS_CONFIG=config/physics/spot-fast.yaml
```

With no override, the runner uses the [shared Spot limits](../config/physics/spot.yaml). In Gazebo, each effective limit is the lower of the Spot config and the world's corresponding robot limit. These effective limits apply to waypoint following, both spline modes, and CHAMP. Curves and waypoint approaches can request lower speeds. The minimalist simulator uses the world values directly.

Check `speed_limits` and `peak_odometry_speed` in `gazebo/feedback.json`. The peaks come from consecutive odometry samples during the active mission. Use `robot_poses.csv` to check sustained speed and `metrics.json` to compare mission timing. A higher configured cap does not guarantee Spot will reach it or track the route at that speed.
