# Changelog

## Unreleased

- Audited the mapping pipeline, DCIST message provider and author Omniplanner fork.
- Added the Jazzy core build, navigation executor, scenario fixtures, run recorder and acceptance tests.
- Validated the Compose model and pure Python navigation logic locally. The Docker-host build, interface report, and both smoke scenarios passed. All 23 Docker tests passed after the account fix.
- Removed the conflicting default Ubuntu login when it occupies the requested container UID, and added explicit test preflight diagnostics.
- Added the isolated graph profile, real Hydra message publisher, binding checks and graph replay acceptance tests. Docker verification passed with the bundled uHumans2 Office artifact.
- Verified the author-fork PDDL-to-FOLLOW run on a synthetic graph with the documented Python 3.12 compatibility patch.
- Verified real-artifact planning and execution against a mesh-checked world generated from the uHumans2 Office graph.
