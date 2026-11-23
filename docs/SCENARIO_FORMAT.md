# Executor-only scenario format

Each scenario is a version-1 YAML file. Its `world` and `actions` paths are relative to the scenario file, or absolute paths inside the container. `mode` is `executor_only`. A scenario declares an identifier, a nonnegative seed for provenance, a positive logical duration in seconds, an ordered event list, and an expected terminal status and detail. Execution uses no random draws. At a common tick, events apply in file order before motion.

The world declares one robot, start pose and speeds, circular footprint, goal tolerance, and a named planar route graph. The frame must be `<robot>/map`. `certified_clearance_radius_m` is the world author's guarantee of free clearance around the full length of each centerline and at its endpoints. The loader checks that clearance covers the robot footprint, all endpoints exist, and the start lies on an edge. Author junctions as waypoints. Split edges where an intermediate waypoint lies on a centerline.

The command file declares a plan ID and ordered FOLLOW paths using planar coordinates. Each successive pair of path positions, including the current pose to the first command, must lie on one explicit edge. Include the shared waypoint at every edge transition. Commands can start or end partway along an edge. The simulator drives to the supplied waypoint positions, a stricter condition than the configured tolerance. There is no automatic routing.

`block_edge` and `unblock_edge` target an undirected edge and carry a positive logical tick. Blocking closes that edge to further travel, including when the center of the robot is already on it. It leaves motion on incident open edges available from their shared waypoint. The world event log records previous and new block states. Core supports authored centerlines and explicit closures. Occupancy grids and semantic graph mappings require later profiles.

See [static fixture](../scenarios/static_follow.yaml), [blocked fixture](../scenarios/blocked_route.yaml), [world](../config/worlds/office_loop.yaml), and [command fixture](../examples/action_sequences/follow_route.yaml).


## Worlds generated from a static DSG

`make generate-world` selects the shortest eligible direct edge between
distinct uppercase-`P` nodes in `MESH_PLACES`, breaking ties by node ID.
Both endpoints must be within 8 cm of the requested floor and the edge must
be 0.5–1.5 m long. One edge makes the expected shortest path unambiguous.
The exporter retains the original XY coordinates and node IDs and validates
the generated world against the selected graph layer.

Mesh mode uses a 0.30 m radius with a 0.02 m clearance margin and a 0.65 m
height. Floor support must come from one connected component of triangles
within the height band and with slopes of at most 15 degrees. The full
swept footprint must lie in that component's projection. Other triangles
within the robot's vertical band are checked as obstacles. The check
conservatively uses each obstacle triangle's full XY projection. The model
uses the reconstructed mesh and treats missing support as unknown. It provides
no clearance evidence for objects absent from that reconstruction.

Idealized mode explicitly assumes the selected static graph edge is traversable.
The output provenance records the selected mode and source hash. The planner
still receives the full graph. The simulator enforces just the exported edge
against the real emitted `FOLLOW`.
