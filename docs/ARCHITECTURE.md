# Architecture

The executor owns a mutable world with robot pose, closed edges, and the logical scenario clock. A single ROS executor thread serializes command acceptance, ticks and result publication. Motion advances in steps of 0.1 simulated seconds, with bounded heading changes and translation. Route membership is validated before execution and each actual movement is checked before changing position. A closure takes effect before movement on its trigger tick.

The scenario runner and robot have separate ROS nodes. The runner waits for discovery, sends a real action sequence, and checks received ROS terminal feedback. The recorder writes its output to a unique directory. Contract tests launch the robot in a separate process to verify preemption, invalid plans, and TF over live ROS.

The Spark-DSG publisher consumes a separate read-only graph input for planner belief. The world remains authoritative for traversability. A physical event changes only the world. A separately sourced and versioned graph snapshot must be published to change belief. There is no automatic repair in executor-only mode.

This simulator supports kinematic planar navigation in explicitly authored corridors. Geometric clearance depends on the world author's certificate. The model provides no physics, sensing, manipulation, or hardware validation.
