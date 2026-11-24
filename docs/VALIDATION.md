# Check your installation

Build the core image, then run these commands from the repository root. [Quick start](../README.md#quick-start)

```bash
make check-compose
make smoke
make test
```

- `make check-compose` checks the headless and RViz Compose configurations.
- `make smoke` runs the three scripted Office missions headlessly. The checkpoints and relocation missions expect success. The closure mission expects a `blocked_path` failure.
- `make test` checks the simulator, Docker mounts, and live ROS executor behavior. The corridor test assertions still expect seven actions. The bundled route now contains six.

## Check planning, replay, and physics

```bash
make test-integration
make build PROFILE=full
make test-integration PROFILE=full
```

The core integration suite checks graph replay and planning with the minimalist simulator. The full suite adds Gazebo planning, walking, and manipulation. All suites run headlessly.

Set `TEST_SUITE=graph`, `planner`, or `physics` to run one suite. The physics suite selects the full image. To include a replay check for your own scene graph, place it in the data mount and pass its container path.

```bash
make test-integration TEST_SUITE=graph DSG=/home/spark/data/scenes/my_scene.json
```

Run `make interfaces` to capture the installed ROS message definitions and live executor topics. [ROS integration](INTERFACES.md)

## Verification record

Earlier Docker-host runs passed the core build, ROS contracts, interface report, graph replay, and planner cases with the earlier profile layout. The saved executor report is under `output/interfaces.BFpskV/` in the workspace where it was generated. The current core and full images still need Docker-host verification.

Local checks for this documentation update passed `make lint PYTHON=.venv/bin/python`, `git diff --check`, Markdown link checks, Bash syntax checks, and Make dry runs for the documented commands. Local replay matched all three scripted scenarios' expected terminal outcomes. The pure Python suite reported 47 passes and the two corridor assertion failures described above. `make check-compose` stopped because the Docker CLI was unavailable.
