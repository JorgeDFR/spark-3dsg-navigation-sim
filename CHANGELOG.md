# Changelog

## Unreleased

- Runtime logs, caches, and test workspaces now use container scratch. Set `DIAGNOSTICS=1` to export logs and troubleshooting files. Run metadata now includes the scene graph checksum and upstream revisions, and PDDL runs store either a single compiled plan or a history when there are replacements.

- Obstacle checks allow 5 cm of vertical clearance for floor height variation. The Scenario Editor shows saved goal clauses and scheduled obstacles across tabs and limits editing handles to the active tab.

- Scenario events now add or remove obstacle boxes. The editor previews box edits live, and obstacle clearance sets the full padding on each horizontal side.

- Added an RViz Scenario Editor for creating missions from a saved 3DSG and reopening existing YAML scenarios. The panel edits robot start poses, PDDL goal clauses, and timed obstacles, and saves scenarios under `output/scenarios/`.

- The terminal shows planning and solver times, a plan table, and one execution line per finished step. PDDL runs save timing for each request in `planning_timings.jsonl`.

- PDDL missions use Heracles and Neo4j for the scene graph in core and full. Scenario object positions are applied before the first graph snapshot.

- Replaced the bundled PDDL missions with Office demos for short moves, inspection, chair relocation, supply delivery, a north-to-south patrol, and a detour while carrying. OmniPlanner supplies separate 3D robot stances and manipulation targets.

- PDDL scenarios can enable `replanning: true` to execute replacement plans after scene changes or traversal failures.

- Timed obstacle boxes close all intersecting route edges with configurable clearance. RViz shows each obstacle alongside the blocked edges. The chair missions start in the open north aisle, the detour takes a longer route around an aisle barrier, and the nearby waypoint mission covers at least eight edges.
