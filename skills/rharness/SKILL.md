---
name: rharness
description: Coordinate robots through the rharness MCP server. The agent plans; the harness validates, schedules, runs and verifies.
---

## Workflow

1. Call `list_robots` to inspect online robots, modes, cameras, `occupied_zones` and closed skill schemas (`effect`, `nominal_duration_s`, `preconditions`, `postconditions`).
2. Call `get_world_state` to read shared `entities`, `locks`, `blocked_zones`, `quarantine`, active/recent runs, `cursor` and `revision`. The `revision` changes when robots, entities, zones, runs or safety state change, not when you read or a robot reports motion. Call `get_snapshot` or `read_sensor` when visual or external sensor evidence is needed.
3. Build a declarative task DAG (`Plan` with `goal` and `tasks`). Assign each task an `id`, `robot`, `skill`, schema-valid `params`, optional `timeout_s`, `priority` (`-100..100`), `depends_on`, and cross-run `after_tasks` (`{run_id, task_id}`). Run independent tasks on different robots in parallel. Never supply zone locks or invent skills.
4. Call `validate_plan(plan, expected_revision?)` first. Fix any reported `error` and review `warnings` (such as currently occupied or blocked zones) before dispatching.
5. Submit with `dispatch_plan(plan, expected_revision?)`, or for a single skill call `dispatch_skill(robot, skill, params, timeout_s?, expected_revision?, wait?)`. On revision-guarded workcells, always pass the latest `expected_revision` and `wait=true`.
6. When not using `wait=true`, save the returned `run_id` and `cursor`, then call `wait_for_event(after=cursor)` and advance `cursor` on each response until the run reaches a terminal state. Do not re-dispatch after a lost response without reconciling via `get_world_state`.
7. Verify outcomes from terminal task status, `entities` and camera snapshots. On failure, preserve unaffected branches and report incomplete work honestly. Never reset scenes or clear quarantine yourself; ask the operator to confirm physical stops.
8. To stop work, call `cancel_skill(run_id, task_id?)` and wait for terminal confirmation.

## Parcel relay

- Read `parcel` and `station` records from `entities` (or `relay` summary). Identify `source`, `destination`, `blocked` flags and each robot's live `relocate` skill schema.
- Choose open stations reachable by the assigned robots. Minimize total straight-line station-to-station distance unless the operator specifies another objective.
- Submit one `dispatch_plan` chain where each leg picks up at the previous leg's `target` and lists the previous task ID in `depends_on`.
- After the run finishes, verify the run succeeded, `parcel.held_by` is null, and `parcel.zone` equals the destination ID. Inspect a snapshot and report the handoff station and run ID.
