# Upstream sources and licenses

The images use Ubuntu 24.04 and ROS 2 Jazzy. Each feature has a `sources.lock.repos` with HTTPS Git URLs and full commit SHAs. Python requirements live alongside the source lock for the feature that installs them.

| Component | Source record |
| --- | --- |
| Executor messages and interfaces from Spot Tools | [Robot interface lock](../dependencies/robot-interface/sources.lock.repos) |
| Spark-DSG, Hydra messages and visualizer, Spot Description, and RViz plugins | [Scene graph lock](../dependencies/scene-graph/sources.lock.repos) |
| Heracles, OmniPlanner, and Fast Downward | [Planning lock](../dependencies/planning/sources.lock.repos), [Heracles requirements](../dependencies/planning/heracles.requirements.txt), [OmniPlanner requirements](../dependencies/planning/omniplanner.requirements.txt) |
| Neo4j Community 5.25.1 | [Compose service](../compose.yaml) |
| libchamp leg trajectories, Gazebo Harmonic, ROS bridge, and joint controllers in the full image | [Physics lock](../dependencies/physics/sources.lock.repos), [Docker build](../docker/Dockerfile.core) |
| Heracles Agents and the optional LLM interface | [Chat lock](../dependencies/chat/sources.lock.repos), [Chat requirements](../dependencies/chat/requirements.txt) |

## Check for dependency updates

```bash
make lock-dependencies
```

The command resolves the JorgeDFR branches listed in [upstreams.repos](../dependencies/upstreams.repos) and prints the path to a new `output/candidate.*.repos` file. It tracks `feature/adjacent-manipulation-replanning` for OmniPlanner and `feat/chatdsg-simulator` for Heracles Agents.

Compare the candidate SHA with the feature lock. To try an update, copy the candidate SHA into the corresponding lock, rebuild the affected image, and run the [installation and integration checks](VALIDATION.md). If you already know the commit you want, edit the feature lock directly.

## Sources and licenses

Spot walking and manipulation posture use the unmodified C++ headers from the libchamp revision pinned by CHAMP's ROS 2 branch. The local adapter passes leg trajectory and crouch displacements into Spot's existing inverse kinematics. CHAMP's ROS packages, Gazebo Classic launch files, odometry, and navigation stack are outside this integration. The full image includes the BSD-3-Clause license and the MIT notices in the bundled Geometry and BasicLinearAlgebra headers. [CHAMP ROS 2 source pin](https://github.com/chvmp/champ/tree/049b33ccaf77847bbea168cbb0a11c260ce119cd/champ/include), [libchamp source and license](https://github.com/chvmp/libchamp/tree/8c50f649b3fd28a123beaf6f9618ddfaa1589559)

The scene graph and visualization pins come from the audited Spark 3DSG pipeline revision. The Spot Tools revision matches the DCIST message provider's gitlink. Earlier core Docker builds and the live interface report exercised these message definitions. Use `make interfaces` to check a new build. [Audited mapping pipeline](https://github.com/JorgeDFR/spark-3dsg-pipeline/tree/553633c834716df29c05f01033e3c37a5b6925e3), [Audited DCIST source](https://github.com/MIT-SPARK/Awesome-DCIST-T4/tree/981c3700b38b54246a39d0596518b421b7c1171b), [Installation checks](VALIDATION.md)

Repository code is [Apache-2.0](../LICENSE). Upstream packages retain their own licensing terms. The Spot Tools MIT license applies to its Python package, while the sibling message package has a placeholder license in its manifest. Confirm its license scope before redistributing an image containing it. The Spot description declares MIT, and the pinned Kimera-RPGO package declares BSD in its manifest. [Spot Python license](https://github.com/robustrobotics/spot_tools/blob/138bda69e9e5e0745e1f1a7bd281083b432b9fab/spot_tools/LICENSE), [Spot message manifest](https://github.com/robustrobotics/spot_tools/blob/138bda69e9e5e0745e1f1a7bd281083b432b9fab/robot_executor_interface/robot_executor_msgs/package.xml), [Spot description manifest](https://github.com/rai-opensource/spot_description/blob/156d1802bfb117f219dbfce7597d283d5fabc968/spot_description/package.xml)


Heracles is GPL-3.0. The publisher preserves the Spark-DSG layers, metadata, and edges in a process-local binary snapshot. The simulator adapter writes the Heracles Neo4j schema using the Neo4j Python driver. The chat interface uses the pinned Heracles query client. The stock exporter reconstructs only a subset of these fields and clears the database during import. The image includes the upstream license at `/opt/heracles/LICENSE`. [Heracles source and license](https://github.com/GoldenZephyr/heracles/tree/75be71bc0500e8e7d6ab54cbbbd45bb167250fe8)


The optional chat image installs the OpenRouter SDK and the shared agent runtime in a separate Python environment. The Heracles Agents fork is GPL-3.0, and the image includes its license at `/opt/heracles-agents/LICENSE`. [Heracles Agents fork](https://github.com/JorgeDFR/heracles_agents)

The prompt files under [chat interface configuration](../config/chat/) include the original scene description and adaptations of the upstream ChatDSG prompts. Those prompt files retain the fork’s GPL-3.0 license. [Original ChatDSG prompts and repository license](https://github.com/JorgeDFR/heracles_agents/tree/c3838191e5d387d8fe5fa10ab3e5cf314cb69901)
