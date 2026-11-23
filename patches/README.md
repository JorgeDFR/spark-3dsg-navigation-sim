# Upstream patches

The core build uses the upstream message package without patches.

## Omniplanner Python 3.12 generic inference

- Base revision `e893e69497229f9eedead7e09c81c22180d7967b` of
  `JorgeDFR/omniplanner`. The planner image patches a separate build copy.
- Python 3.12 exposes an empty `__type_params__` tuple for the fork's
  classic `Generic[T]` wrappers. The original fallback only handles `None`,
  so the planner infers `SymbolicContext[]`. The ROS compiler then loops
  between its wrapper fallback and the bare `PddlPlan` overload after the
  solver has produced a valid symbolic plan.
- The patch uses `__parameters__` when `__type_params__` is empty. The image
  checks nested wrapper dispatch on Python 3.12. The ROS PDDL-to-FOLLOW test
  exercises the original failure path.
- Upstream issue or PR has not been filed. Remove this patch when the
  locked author-fork revision handles empty type parameters and passes the
  planner acceptance test.

[Source at the base revision](https://github.com/JorgeDFR/omniplanner/blob/e893e69497229f9eedead7e09c81c22180d7967b/omniplanner/src/omniplanner/functor.py#L14)
