# Project rules

- Use Linux Docker Engine and Compose on the host. Build, ROS execution, runtime dependency installation and integration tests run inside containers. Repository-only lint and pure Python unit tests may use an ignored local virtual environment.
- Use Ubuntu 24.04 and ROS 2 Jazzy. Core is CPU-only and headless. Run as non-root `spark` matching host UID/GID. Mount input read-only and write artifacts only to the output mount.
- Build from HTTPS vcstool locks with full commit SHAs. Resolve branch manifests only for maintenance. Keep imported source unchanged. Prefer remaps, config and adapters. Document any patches with the base SHA, reason, upstream issue or PR, and removal condition.
- Reuse actual upstream message types. Audit source and licensing before reuse. Generate installed interface and live topic reports before claiming compatibility.
- Keep simulated traversability and semantic graph belief independent. Reject invalid inputs and unsupported actions explicitly. Keep smoke fixtures self-contained and offline at runtime.
- Record which acceptance commands ran. Keep planner integration behind core gates. Keep Gazebo, Nav2, live Hydra, Neo4j, hardware, GPU weights and Fleetlink out of core.
