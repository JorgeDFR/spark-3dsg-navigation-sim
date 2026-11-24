# Upstream sources and licenses

Both Docker images use Ubuntu 24.04 and ROS 2 Jazzy. The checked-in locks identify the exact upstream revisions used at build time.

| Component | Source record |
| --- | --- |
| Executor messages from Spot Tools | [Core lock](../dependencies/locks/v1.lock.repos) |
| Spark-DSG and Hydra messages | [Graph lock](../dependencies/locks/graph.lock.repos) |
| OmniPlanner and Fast Downward | [Planner lock](../dependencies/locks/planner.lock.repos) and [planner patch](../patches/README.md) |
| Spot description, Hydra Visualizer dependencies, and Kimera-PGMO | [Visualization lock](../dependencies/locks/visualization.lock.repos) |
| Gazebo Harmonic, ROS bridge, and joint controllers in the full image | [Docker build](../docker/Dockerfile.core) |

The scene graph and visualization pins come from the audited Spark 3DSG pipeline revision. The Spot Tools revision matches the DCIST message provider's gitlink. Earlier core Docker builds and the live interface report exercised these message definitions. Use `make interfaces` to check a new build. [Audited mapping pipeline](https://github.com/JorgeDFR/spark-3dsg-pipeline/tree/553633c834716df29c05f01033e3c37a5b6925e3), [Audited DCIST source](https://github.com/MIT-SPARK/Awesome-DCIST-T4/tree/981c3700b38b54246a39d0596518b421b7c1171b), [Installation checks](VALIDATION.md)

Repository code is [Apache-2.0](../LICENSE). Upstream packages retain their own licensing terms. The Spot Tools MIT license applies to its Python package, while the sibling message package has a placeholder license in its manifest. Confirm its license scope before redistributing an image containing it. The Spot description declares MIT, and the pinned Kimera-RPGO package declares BSD in its manifest. [Spot Python license](https://github.com/robustrobotics/spot_tools/blob/138bda69e9e5e0745e1f1a7bd281083b432b9fab/spot_tools/LICENSE), [Spot message manifest](https://github.com/robustrobotics/spot_tools/blob/138bda69e9e5e0745e1f1a7bd281083b432b9fab/robot_executor_interface/robot_executor_msgs/package.xml), [Spot description manifest](https://github.com/rai-opensource/spot_description/blob/156d1802bfb117f219dbfce7597d283d5fabc968/spot_description/package.xml)
