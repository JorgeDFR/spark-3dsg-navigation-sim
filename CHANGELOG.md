# Changelog

## Unreleased

- The terminal shows planning and solver times, a plan table, and one execution line per finished step. PDDL runs save timing for each request in `planning_timings.jsonl`.

- PDDL missions use Heracles and Neo4j for the scene graph in core and full. Scenario object positions are applied before the first graph snapshot.

- Replaced the bundled PDDL missions with Office demos for short moves, inspection, chair relocation, supply delivery, a north-to-south patrol, and a detour while carrying. OmniPlanner supplies separate 3D robot stances and manipulation targets.

- PDDL scenarios can enable `replanning: true` to execute replacement plans after scene changes or traversal failures.

- Timed obstacle boxes close all intersecting route edges with configurable clearance. RViz shows each obstacle alongside the blocked edges. The chair missions start in the open north aisle, the detour takes a longer route around an aisle barrier, and the nearby waypoint mission covers at least eight edges.
