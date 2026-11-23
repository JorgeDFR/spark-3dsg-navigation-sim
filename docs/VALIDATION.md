# Acceptance status

| Gate | Evidence |
|---|---|
| M0 source audit and `make interfaces` | Mapping, DCIST, Spot, author fork and upstream reference inspected. Exact source SHAs recorded. Docker-host run generated `output/interfaces.BFpskV/`. |
| M1 `make check-compose` | Passed in this workspace with standalone Compose v2.40.3. |
| M1 `make lint` | Passed in this workspace using `make lint PYTHON=.venv/bin/python`. |
| M1 `make build PROFILE=core` | Passed again after the account fix with image ID `sha256:4c3660f6f0bed899525369e9ae34ba7c434716bc760d8f3a5818b294d`. |
| M1 `make test` | Passed on the corrected Docker image. Preflight validated the account, IDs and mounts. All 23 tests passed, including ROS contracts and end-to-end runs. Pytest cache writes are now disabled for subsequent runs. |
| M2 pure Python tests | 18 passed in this workspace with `PYTHONPATH=src/spark_navigation_sim .venv/bin/python -m pytest -q tests/unit`. |
| M2 `make smoke` | Passed on the Docker host. `static_follow` reached the waypoints and `blocked_route` reported `blocked_path` as expected. The corrected image also passed the pytest end-to-end scenarios. |
| M3 graph profile | Docker-host `make test-integration PROFILE=graph` passed all three tests in 7.59 seconds with the bundled uHumans2 Office artifact. This verifies binary replay and independent late-subscriber decoding. |
| M4 planner | Docker-host planner build and synthetic end-to-end acceptance passed after the Python 3.12 wrapper fix. The fork received `(visited-place p2)`, emitted one `FOLLOW`, and the robot traveled 2.0 m with zero final position error. Run `static_pddl__5daaf9c26aec45c299248a1aec5caca2`. |
| Mapping-artifact navigation | Docker-host planner build and `make test-mapping-world FLOOR_Z=1.0` passed with the bundled uHumans2 Office graph. Mesh mode selected `P176233 → P176236`. The fork received `(visited-place p176236)`, and one `FOLLOW` moved the robot 0.500002 m with zero final position error. Run `static_pddl__2405cdeede7545d18eecd79769d66ee4`. The pinned reader loaded the v1.1.1 artifact with an encoding warning. |
| M5 | Logical `block_edge` and `unblock_edge` tested in the domain. The ROS blocked-route scenario passed. Graph experiments remain pending. |
| M6 | Optional native profile source audited. Implementation pending. |

The unit tests check deterministic trace replay, per-tick motion bounds, interruption before further movement, same-tick event order, preemption and duplicate IDs, invalid paths and malformed worlds. The ROS tests exercise separate-process DDS, result identities, progress, TF, scenario exit status, and recorder output.

The Docker-host results are from user-provided terminal output and the saved synthetic planner run artifacts. This workspace has no Docker Engine connection. The README lists the local Docker acceptance commands.
