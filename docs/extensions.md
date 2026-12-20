# Extension points

## Add a robot over ROS 2

Publish these interfaces on the shared `ROS_DOMAIN_ID`:

1. `/<id>/s1_manifest` (`std_msgs/msg/String`, transient-local): JSON matching `Manifest` (`id`, `hardware`, `policy`, `mode`, `skills`, `cameras`) plus `heartbeat_unix_s`, `status` (`ready` | `busy`), and optional `occupied_zones` (`list[str]`).
2. `/<id>/execute_skill` (`rharness_interfaces/action/ExecuteSkill`): validate skill/params, execute, obey cooperative cancel, return terminal `Result`.
3. `/<id>/joint_states` (`sensor_msgs/msg/JointState`).
4. `/<id>/<camera>/image_raw` (`sensor_msgs/msg/Image`, `rgb8`) for each camera listed in `manifest.cameras`.
5. `/tf`: `world` → `<id>/base_link`.
6. Optional `/rharness/entities` (`std_msgs/msg/String`): JSON array of `Entity` dicts.

`RosBackend` scans `/<id>/s1_manifest` periodically and attaches any valid robot ID and hardware string automatically (pass `allowed_robots` / `allowed_hardware` only if you want to restrict discovery).

## Add a Python backend (single or multi-backend)

Implement the `Backend` protocol in [rharness/contracts.py](../rharness/contracts.py):
- `async start(fleet)` — call `fleet.register(manifest)`, `fleet.observe(robot, pose=..., joints=..., occupied_zones=...)`, `fleet.frame(robot, camera, jpeg)`, `fleet.set_entities(entities, namespace=...)`, and `fleet.change(message)`.
- `async close()` — release resources cleanly.
- `async execute(robot, skill, params, timeout_s, feedback, cancel) -> Result` — return only when stopped; raise `StopUnconfirmed` if the stop cannot be confirmed.

Optional hooks:
- `validate_plan(tasks)` — synchronous, side-effect-free validation in topological order.
- `task_zones(spec, contract)` — return a subset of `contract.possible_zones()` for dynamic geometry checks.
- `blocked_zones()` — return zones currently blocked by external sensors or rules.
- `check_revision(expected_revision)` / `on_dispatch(tasks)` — enforce optimistic concurrency revisions.
- `world_view(fleet)` / `telemetry()` — backend-specific read-only views.

Combine multiple backends in one `Fleet`:

```python
from rharness.fleet import Fleet

fleet = Fleet([backend_a, backend_b])
```

Or repeat `--backend` on the CLI (for example `python -m rharness --backend sim --backend ros`). `interactive` runs isolated and cannot be combined with other backends.

`CompositeBackend` enforces exclusive robot-ID ownership, merges `blocked_zones` and partitions `validate_plan` slices in topological order per backend. `Fleet` merges every backend's entities and enforces shared-zone exclusion and quarantine across all of them.

## Swap an apartment policy

Pass `Policy(manifest, generator_fn)` tuples to `SimBackend(policies=(...,))`. Yield `(progress, status)` steps on the scene thread and end with `(1.0, summary)` only after verification. Raise `ValueError` for a controlled failure; unexpected exceptions quarantine the robot.

## Quarantine recovery

An unconfirmed stop latches the robot and its zones in `fleet.quarantine`. Only the operator may clear it after confirming the robot has stopped:
- HTTP: `POST /api/robots/<id>/quarantine/clear`
- Python: `fleet.clear_quarantine(robot, reason="...")`

Quarantine clearance is intentionally excluded from MCP tools. The HTTP endpoint has no authentication, so this separates the agent's tools from the operator's controls without enforcing it against local processes.
