# rharness

A harness that enables AI agents to use robots in fleet coordination: the agent plans, and the harness validates, schedules, runs and verifies.

The default workcell runs in MuJoCo with a live camera, a React console and a single MCP server. It needs no API key, model server or ROS installation. The harness never plans routes or injects fixed missions.

![A live parcel handoff with the agent's MCP calls alongside the MuJoCo camera](docs/handoff.png)

## Design

| Layer | Responsibility | Output / Interface |
| --- | --- | --- |
| **System 2 (AI Agent)** | Reads live robots, world entities, cameras and sensors; decides which robot does what and in what order. | Declarative task DAG (`Plan`), `validate_plan`, `dispatch_plan`, `dispatch_skill`, `cancel_skill`, `wait_for_event`. |
| **Harness (`Fleet` + MCP)** | Enforces contracts, dry-run validation, dependencies, active locks, persistent zone occupancy, sensor blocks, quarantine and measured results. | One MCP surface at `/mcp` across all backends. Zero server-side planning. |
| **System 1 (Robot Controller)** | Executes one `(skill, params)` call locally, streams progress, obeys cancel and returns a verified terminal `Result`. | Any policy behind `Manifest` (IK, raster sweep, RL, VLA, ROS 2 action, hardware driver). |

## Add a Robot

### Option A — ROS 2 auto-discovery

Start your robot node on the same `ROS_DOMAIN_ID` publishing:

1. `/<id>/s1_manifest` (`std_msgs/msg/String`, transient-local): JSON `Manifest` (`id` matching the topic, `hardware`, `policy`, `mode`, `skills`, `cameras`) plus three envelope fields: `heartbeat_unix_s` (manifests more than 10 s old are ignored), `status` (`ready` or `busy`, checked but not used for scheduling) and optional `occupied_zones`.
2. `/<id>/execute_skill` (`rharness_interfaces/action/ExecuteSkill`): validate skill/params, execute, honor cancel, return terminal `Result`.
3. `/<id>/joint_states` (`sensor_msgs/msg/JointState`).
4. `/<id>/<camera>/image_raw` (`sensor_msgs/msg/Image`, `rgb8`) for each camera declared in `manifest.cameras`.
5. `/tf`: `world` → `<id>/base_link`.
6. Optional `/rharness/entities` (`std_msgs/msg/String`): JSON array of shared `Entity` records.

What happens automatically:
- `RosBackend` discovers `/<id>/s1_manifest` (any valid ID, any hardware string), attaches the action client, joint, TF and declared camera subscriptions, and registers the robot on `Fleet`.
- `Fleet` emits a wake-worthy `robot` event and updates `list_robots`, `get_world_state`, `zones` and `/api/cameras/<id>/<camera>/stream`.
- System 2 can immediately validate and dispatch plans using the new robot.

### Option B — Python multi-backend fleet

Pass a sequence of `Backend` instances to `Fleet`:

```python
from rharness.fleet import Fleet
from rharness.ros import RosBackend
from rharness.sim import SimBackend

fleet = Fleet([SimBackend(), RosBackend()])
```

Or via CLI:

```sh
python -m rharness --backend sim --backend ros
```

What happens automatically:
- `CompositeBackend` enforces exclusive robot-ID ownership (duplicate IDs from another backend are rejected).
- `Fleet` merges `entities` and `blocked_zones`, partitions `validate_plan` slices in topological order per backend, and enforces shared-zone exclusion and quarantine across all backends.

## Run the workcell

From a checkout, use Python 3.12, Node.js 22 or newer, npm and Make. Headless Linux also needs EGL (`sudo apt-get install python3-venv libegl1 libgl1-mesa-dri make`).

```sh
make demo
```

Open [the console](http://127.0.0.1:8000). The operator sets the destination, blocks/unblocks shared handoff pads, shuffles scenes or clears quarantine. Connect an MCP agent to `http://127.0.0.1:8000/mcp` to plan and run the delivery.

### Apple Silicon

```sh
unset MUJOCO_GL
make check PYTHON=python3.12
make demo
```

On macOS, MuJoCo uses offscreen Apple CGL on the scene worker. Avoid Linux EGL settings and GLFW in the macOS process.

## Connect an agent

[Set up Codex, Claude Code, Antigravity or DeepSeek Harness](docs/agents.md). All backends share the same Streamable HTTP MCP endpoint at `http://127.0.0.1:8000/mcp` and the same [fleet skill](skills/rharness/SKILL.md).

Core tools:
- `list_robots()` — live manifests, closed skill schemas, cameras, `occupied_zones`.
- `get_world_state()` — shared `entities`, robots, locks, `blocked_zones`, quarantine, runs, cursor and the planning `revision` to pass back as `expected_revision`.
- `validate_plan(plan, expected_revision?)` — side-effect-free whole-plan check.
- `dispatch_plan(plan, expected_revision?)` — atomic DAG enqueue.
- `dispatch_skill(robot, skill, params, timeout_s?, expected_revision?, wait?)` — single skill call (supports stepped closed-loop control with `expected_revision` and `wait=true`).
- `cancel_skill(run_id, task_id?)` — cooperative stop request.
- `wait_for_event(after, timeout_s?)` — event-driven wake on terminal results, faults or environment changes.
- `get_snapshot(robot, camera?)` — JPEG camera image.
- `read_sensor(source_id)` — independent sensor reading (when sensors are configured).

## Profiles

| Command | Workcell | Execution |
| --- | --- | --- |
| `make demo` | Parcel relay | Local MuJoCo dynamics, shared camera, `parcel` and station `entities`, agent-only planning |
| `make apartment` | Arm and vacuum | Local MuJoCo scene with block/debris `entities`, operator reset, takeover, recording and fault injection |
| `rharness --backend interactive --port 8100` | Arm and vacuum | Isolated MCP + sensor ingress only, revision-guarded stepped control and Wi-Fi desk gating |
| `python -m rharness --backend ros` | ROS 2 Jazzy | Dynamic discovery of any robot ID, hardware, cameras, TF and `/rharness/entities` |

All profiles use [contracts](rharness/contracts.py), [Fleet](rharness/fleet.py) and one [MCP server](rharness/mcp_server.py).

Use one server on a trusted workstation. The CLI binds to loopback without authentication. State lives in memory (up to 8 active runs, 24 retained runs, 150 events). Operator quarantine clearance is HTTP-only (`POST /api/robots/<id>/quarantine/clear`) and never exposed as an MCP tool. That keeps it out of the agent's tool list but is not access control: any local process can call the endpoint, including an agent with shell access.

## Benchmarks

- **Parcel relay:** `.venv/bin/python -m benchmarks.run codex --layouts 1 --out benchmark-results/relay-smoke` ([results](docs/agent-comparison.md))
- **Apartment mixed-robot:** `.venv/bin/python -m benchmarks.apartment codex --out benchmark-results/apt-smoke` (add `--fault` for mid-run failure recovery; [results](docs/apartment-trials.md))
- **Interactive desk:** `.venv/bin/python -m benchmarks.interactive --out benchmark-results/desk-example` ([results](docs/interactive.md))
- **RoboDojo:** [dual ARX X5 evaluation](docs/robodojo.md) ([pilot](docs/robodojo-pilot.md), [max-effort](docs/robodojo-max.md), [closed-loop](docs/robodojo-feedback.md))

## Verify

```sh
make check
```

Runs React component tests, `ruff check`, `ruff format --check`, and `pytest --cov=rharness`, including formal and exhaustive checks. Most Z3 checks prove properties of small models written in the tests; the exhaustive checks run the production functions over bounded domains:
- `tests/test_proof_no_planner.py` — no `deliver_parcel` tool, relay `route` field or `/api/demo`; on six representative plans plus stale-revision, teleop and quarantine cases, `Fleet.validate()` leaves state untouched and agrees with `Fleet.dispatch()`.
- `tests/test_proof_relay_validation.py` — a Z3 model of the relay chain guard (4 stations, 2 legs) and the production `validate_relay_chain` enumerated over 3 stations and 2 legs.
- `tests/test_proof_scheduler.py` — a Z3 inductive proof over a two-robot, one-zone model of admission (single active task, mutual zone exclusion across active, persistent, teleop and quarantine holders, dependency soundness, quarantine latch, sensor blocks, self-evacuation liveness, `check_desk` subsumption, task `priority` and cross-run `after_tasks`), plus the production `can_admit_job` checked on all 512 boolean input combinations and a runtime priority and `after_tasks` scenario.
- `tests/test_proof_multibackend.py` — runtime tests of `CompositeBackend` exclusive ownership, cross-backend zone exclusion and per-backend slice validation, with a small Z3 ownership model.
- `tests/test_interlock.py` & `tests/test_motion_proof.py` — finite induction over the production `check_desk`, and Z3 real-arithmetic bounds on the production `waypoint`.

Run `make packaging-check` to build and smoke-test the installable wheel outside the checkout.

## License

[Apache-2.0](LICENSE).
