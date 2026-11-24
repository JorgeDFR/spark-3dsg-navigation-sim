# Integrate with ROS 2

After building the core image, generate a report for your installation.

```bash
make interfaces
```

Read the discovered topics, executor node info, and installed message definitions under `output/interfaces.*/`. The table below lists the executor topics for the bundled `hilbert` scenarios. Use the report to confirm the live endpoints for your build.

## Send commands to the simulator

Open a core container with `make shell`, then launch the standalone minimalist executor. It uses the scenario's initial state and waits for ROS commands.

```bash
ros2 launch spark_navigation_sim executor_only.launch.py scenario:=scenarios/validation/inspect_and_relocate.yaml
```

Use the same `ROS_DOMAIN_ID` for the executor and your ROS clients.

| Use | Topic | Type |
| --- | --- | --- |
| Send a plan | `/hilbert/nav_executor/action_sequence` | `robot_executor_msgs/msg/ActionSequenceMsg` |
| Collect terminal action results | `/hilbert/nav_executor/action_result` | `robot_executor_msgs/msg/ActionResultMsg` |
| Observe action progress | `/action_done` | `robot_executor_msgs/msg/ActionDoneMsg` |
| Track the robot | `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` |
| Display route and robot markers | `/hilbert/sim/markers` | `visualization_msgs/msg/MarkerArray` |

Set `robot_name` to the scenario's robot and use a fresh `plan_id` for each submission. A new accepted plan preempts the previous plan. Use `hilbert/map` for path and task coordinates in the bundled scenes. [Supported actions and constraints](SCENARIO_FORMAT.md#write-a-scripted-action-sequence)

Subscribe to the result topic with reliable `KEEP_ALL` history to collect bursts of terminal results, including preemptions. Use `plan_id` and the zero-based `action_index` to match results to commands. The robot's TF chain is `hilbert/map` → `hilbert/odom` → `hilbert/base_link`.

## Replay a scene graph

```bash
make graph-publish FRAME=hilbert/map \
  DSG=/home/spark/data/scenes/examples/uhumans2_office_ade20k_full_dsg_with_mesh.json
```

The publisher sends a full `hydra_msgs/msg/DsgUpdate` snapshot on `/hilbert/sim/graph` once per second. The payload omits the mesh. Press **Ctrl+C** to stop replay. For a PDDL scenario, `make run` handles graph replay, planning, and action execution together.
