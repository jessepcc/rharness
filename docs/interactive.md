# Interactive arm and vacuum

The goal is to place the cyan block in its bin, park the arm, and sweep the desk mat. An arm left unparked or a vacuum inside `x > 3.0` reports `desk` in `occupied_zones`, blocking the other robot even between runs.

## Run

```sh
make setup
.venv/bin/rharness --backend interactive --port 8100 --speed 10
```

Run the example policy in a second terminal:

```sh
.venv/bin/python -m benchmarks.desk_policy http://127.0.0.1:8100/mcp
```

## Unified MCP interface

The interactive profile uses the same MCP server as every other backend, with HTTP isolation (only `/mcp` and `/sensors/...` are mounted; `/api/*` returns 404). Ground-truth block coordinates are never published in `entities`.

| Tool | Usage |
| --- | --- |
| `get_world_state()` | Reads `revision`, `cursor`, robots (pose, measured `xy`, `attached`, `parked`, `occupied_zones`), static `desk` entity, `sensors`, `max_steps`, `locks`, `blocked_zones`, `last_run` and `quarantine`. |
| `validate_plan(plan, expected_revision)` | Dry-run validation against workspace bounds, single-action cap, revision and quarantine. |
| `dispatch_skill(robot, skill, params, expected_revision=..., wait=true)` | Executes one bounded kinematic step (≤ 20 ticks, 2 cm/tick arm, 5 cm/tick vacuum) and returns `{run_id, task_id, cursor, status, message, feedback, world}`. |
| `get_snapshot(robot)` | Captures a fresh JPEG from the robot camera. |
| `read_sensor(source_id)` | Reads independent camera or Wi-Fi occupancy metadata (plus fresh JPEG when available). |
| `cancel_skill(run_id)` | Requests stop on an active run. |

Always check `status` and `feedback.reached` after each step. Any configured `wifi_occupancy` source for `desk` must be fresh and `occupied=false` at admission and before each substep.

## Verification

```sh
.venv/bin/python -m pytest -q tests/test_interlock.py tests/test_motion_proof.py tests/test_proof_scheduler.py
.venv/bin/python -m benchmarks.interactive --out benchmark-results/desk-replay
```

Historical model-free trial data lives in [desk-trials.json](desk-trials.json). It was recorded with the earlier `observe` and `act` tools, before commit 3f5856c moved this profile onto the shared MCP surface. Rerun `benchmarks.interactive` for results from the current interface.
