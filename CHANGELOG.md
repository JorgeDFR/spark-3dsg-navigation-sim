# Changelog

## Unreleased

- PDDL missions use Heracles and Neo4j for the scene graph in core and full. Scenario object positions are applied before the first graph snapshot.

- The Office PDDL test mission now inspects an object and relocates a chair. The planner adapter resolves 3D pick and place targets for the simulator's reach check.
