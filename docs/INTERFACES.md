# ROS interfaces

The tables below document the source audit. A Docker-host run generated the core report at `output/interfaces.BFpskV/`. The report files remain on that host. `make interfaces` generates `ros2 interface show`, `ros2 topic list -t`, and `ros2 node info` output in `output/interfaces.*/` from a running core executor.

## Executor-only endpoints

| Flow | Topic for hilbert | Type |
|---|---|---|
| Command | `/hilbert/nav_executor/action_sequence` | `robot_executor_msgs/msg/ActionSequenceMsg` |
| Per-action result | `/hilbert/nav_executor/action_result` | `robot_executor_msgs/msg/ActionResultMsg` |
| Mission progress | `/action_done` | `robot_executor_msgs/msg/ActionDoneMsg` |
| Dynamic transform | `/tf` | `tf2_msgs/msg/TFMessage`, `hilbert/odom` → `hilbert/base_link` |
| Static transform | `/tf_static` | `tf2_msgs/msg/TFMessage`, `hilbert/map` → `hilbert/odom` |
| Route and robot markers | `/hilbert/sim/markers` | `visualization_msgs/msg/MarkerArray` |

The locked `ActionSequenceMsg` carries a string `plan_id`, string `robot_name`, and `ActionMsg[] actions`. `ActionMsg.FOLLOW` carries `nav_msgs/Path`. Path headers must use the world frame. Individual pose headers may inherit it with an empty frame. The executor validates finite planar positions and unit quaternions. It uses position waypoints and derives heading from each traversed segment, as the upstream FOLLOW converter reduces paths to XY. ROS timestamps use the node clock in wall-time mode. [Spot message definitions](https://github.com/robustrobotics/spot_tools/tree/138bda69e9e5e0745e1f1a7bd281083b432b9fab/robot_executor_interface/robot_executor_msgs/msg), [Spot FOLLOW conversion](https://github.com/robustrobotics/spot_tools/blob/138bda69e9e5e0745e1f1a7bd281083b432b9fab/robot_executor_interface/robot_executor_interface_ros/src/robot_executor_interface_ros/action_descriptions_ros.py#L74)

Results echo `plan_id`, `robot_name`, `action_type`, and zero-based `action_index`, with `status` and `detail`. Once a plan is accepted, every action receives one terminal result during normal execution. A new ID preempts active and queued actions of the prior plan. If an action fails, remaining actions receive `PREEMPTED` with `prior_action_failed`. IDs are single-use across the lifetime of a process, including after completion. Wrong-robot messages, empty plans, and malformed IDs leave the active plan untouched and are logged as rejected envelopes. Known action types emit `ActionDoneMsg` on success or failure, with the FOLLOW waypoints actually reached. Preemptions only emit results.

## Author-fork endpoints from source

The source node constructs `omniplanner_ros`. Its launch file renames it to `omniplanner_node`. With namespace `hilbert`, that name override, and plugin key `visit_objects_pddl`, the resulting endpoints would be:

| Flow | Resolved topic | Type and evidence |
|---|---|---|
| Scene graph in | `/hilbert/omniplanner_node/dsg_in` | `hydra_msgs/msg/DsgUpdate`, private `~/dsg_in` |
| PDDL goal in | `/hilbert/omniplanner_node/visit_objects_pddl/pddl_goal` | `omniplanner_msgs/msg/PddlGoalMsg`, plugin key prefixes `pddl_goal` |
| Compiled plan out | `/hilbert/omniplanner_node/compiled_plan_out` | `robot_executor_msgs/msg/ActionSequenceMsg` for the `robot_executor` adaptor, published at an absolute topic based on `robot_name` |
| Executor feedback | — | The fork's `RobotPlanningAdaptor` publishes plans and queries TF. It creates no result or progress subscription. |

[Author node and topic construction](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner_ros/src/omniplanner_ros/omniplanner_node.py), [Author PDDL goal type](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner_msgs/msg/PddlGoalMsg.msg), [Author launch name](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner_ros/launch/omniplanner.launch.yaml)

`GotoObjectDomain` was verified in the synthetic navigation run with a navigation-only goal such as `(visited-place <verified-symbol>)`. Its `goto-poi` operator compiles to `Follow`. An inspection goal can emit `Gaze`. The fork grounds legacy navigation against `MESH_PLACES` and accesses the object layer, so external datasets need a separate planner eligibility check. The fixture goal `(visited-place p2)` produced one successful `FOLLOW`. [PDDL domain](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner/src/dsg_pddl/domains/GotoObjectDomain.pddl), [PDDL compiler](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner_ros/src/omniplanner_ros/pddl_planner_ros.py#L145), [Grounding code](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner/src/dsg_pddl/grounding/legacy.py#L135)

At the mapping Hydra revision, `DsgUpdate` contains `header`, `uint8[] layer_contents`, delete arrays, `full_update`, and `sequence_number`. The fork consumes full snapshots via `from_binary` on the first message and `update_from_binary` on later messages. Its subscriber defaults to volatile QoS. The graph publisher sends reliable, transient-local full snapshots once per second on `/<robot>/sim/graph`. It serializes the locked Spark-DSG graph without the mesh. The graph integration test uses a late volatile subscriber. Binary replay passed on the uHumans2 Office mapping graph. The author fork also consumed and grounded the synthetic snapshot in the end-to-end planner run. [Hydra wire definition](https://github.com/MIT-SPARK/Hydra/blob/1e89319efd59d73bd189664bf8fa6f9c7e56c5ca/hydra_msgs/msg/DsgUpdate.msg), [Author binary subscriber](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner_ros/src/omniplanner_ros/hydra_ros.py)

Static plan evaluation can observe action results in the simulator recorder. Closed-loop repair requires an explicit receipt and mission-progress path in the author fork, with an acceptance test showing that a graph change affects the remaining plan. The upstream repair node is a reference for that work. [Upstream repair node](https://github.com/MIT-SPARK/Omniplanner/blob/e0e74b94b22e0acc04145fc806714f35d4a8a30a/omniplanner_ros/src/omniplanner_ros/omniplanner_repair_node.py)
