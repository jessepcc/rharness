# Changelog

All notable changes to `rharness` are documented here.

## 0.2.0 - 2026-12-27

### Added

- Ring-main gas-leak multi-robot scenario in MuJoCo (`scout`, `drone`, and `operator` robots) with conflicting sensor evidence, permitted venting, an offline fixed detector, and a shifted open point.
- Station-based arm connector layer (`rharness/stations.py`) shared by the MoveIt 2 (`rharness/moveit.py`) and experimental LeRobot (`rharness/lerobot.py`) backends, configured via JSON files (`--arm`) with no custom driver required.
- Multi-backend fleet composition (`CompositeBackend`) with exclusive robot ownership and cross-backend zone locking.
- Site configuration (`--site`) with scalar/camera sensors, HTTP ingestion endpoints, alarm hysteresis, and entry interlocks.
- Task outcome verification (`expect` checks with `within_s` and `hold_s`) measured independently of robot-reported status.
- Seeded benchmark runner (`python -m benchmarks.run`) with a scripted MCP reference policy and adapters for external MCP agent CLIs.
- `--version` CLI flag, `rharness.__version__`, GitHub release workflow, and issue templates.

### Changed

- Removed server-side planning so external MCP agents own all planning while `rharness` handles validation, scheduling, zone arbitration, interlocks, and verification.
- Kept zones locked around offline robots until they reconnect or an operator releases them.
- Kept interlock-tripped zones shut after a high reading expires until the same sensor reads below the reopen threshold.
- Stopped robots immediately on Ctrl+C / shutdown before waiting for open HTTP responses, and recorded who cancelled each task.
- Trimmed `wait_for_event` payloads to avoid resending static site configuration on every update.
- Synchronized package version `0.2.0` across `pyproject.toml`, `web/package.json`, `web/package-lock.json`, and the ROS 2 packages.

### Fixed

- Cleared stale entity diffs on incident resets (`SimBackend.new_incident` / `Fleet.clear_history`) and site reinstalls via `Board.set_entities(..., baseline=True)`.
- Fixed interlock hysteresis for zero and negative thresholds (`Interlock.reopen_below`), switched denial reading formatting from `:.0f` to `:g`, and isolated per-namespace interlock trips and exemptions so one exemption cannot bypass another interlock on the same zone.
- Collected gate sensors across all interlocks on a zone in the operator console site map.
- Excluded `__pycache__` and `.pyc` files from wheel builds.
