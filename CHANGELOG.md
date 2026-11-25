# Changelog

## Unreleased

- PDDL missions use Heracles and Neo4j for the scene graph in core and full. Scenario object positions are applied before the first graph snapshot.

- The Office PDDL test mission now inspects an object and relocates a chair. OmniPlanner supplies separate 3D robot stances and manipulation targets.

- PDDL scenarios can enable `replanning: true` to execute replacement plans after scene changes or traversal failures.
