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

The core integration suite checks graph replay, Heracles database updates, and planning with the minimalist simulator. The full suite adds Gazebo planning, walking, and manipulation. All suites run headlessly.

Set `TEST_SUITE=graph`, `planner`, or `physics` to run one suite. The physics suite selects the full image. To include a replay check for your own scene graph, place it in the data mount and pass its container path.

```bash
make test-integration TEST_SUITE=graph DSG=/home/spark/data/scenes/my_scene.json
```

Run `make test-integration TEST_SUITE=planner` to verify that scenario object overrides reach OmniPlanner and that subsequent database edits appear on the Heracles ROS topic. It also tests adjacent manipulation, replacement routing after a closure, resuming while holding an object, and an unsolvable closure. The tests capture `DsgUpdate.msg`, `topic-list.txt`, and `topic-info.txt` under `output/integration-tests.*/results/`.

Run `make interfaces` to capture the installed ROS message definitions and live executor and planner topics. [ROS integration](INTERFACES.md)