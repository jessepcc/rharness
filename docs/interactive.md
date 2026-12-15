# Interactive arm and vacuum

The goal is to put the cyan block in its bin, then clean the mat below the desk. The arm must be empty and parked before the vacuum enters. The vacuum must leave before the arm moves again. A completed motion can leave a robot occupying the desk, so this rule applies even when the scheduler has released its action lock.

## Run a policy

Use the [checkout setup](../README.md#run-the-demo) with Python 3.12. Start the server in one terminal.

```sh
make setup
.venv/bin/rharness --backend interactive --port 8100 --speed 10
```

Run the [example policy](../benchmarks/desk_policy.py) in another terminal from the same checkout.

```sh
.venv/bin/python -m benchmarks.desk_policy http://127.0.0.1:8100/mcp
```

This example needs no sensor configuration. It uses a simulated camera and a fixed calibration. Use a fresh scene for the next trial. Restarting this isolated process clears its state. Avoid repeating the entire policy after a lost response.

The interactive server offers Streamable HTTP MCP and optional [local sensor uploads](sensors.md). It has no dashboard, reset, direct plan submission or scoring endpoint. The original relay and apartment profiles retain their full skills. General-purpose agents can connect to the interactive URL as ordinary MCP clients. No model account, client registration or code execution service is required.

## One control loop

The design draws on [JustRUA's short absolute motions](https://zefanw.github.io/JustRUA/) and [Open-RUA's ordinary Python client](https://github.com/Open-RUA/uni-robot-agent/blob/main/docs/code-as-policy.md). Python runs in the caller's process. Its [client](../rharness/client.py) invokes the same tools as remote agent decisions. The server accepts data and never evaluates policy source code.

| Tool | Result and decision |
| --- | --- |
| `observe()` | Robot IDs, online status, closed skill schemas, base poses, joints, measured XY, desk limits, sensor metadata, last action and revision. Choose robots by advertised capability. |
| `get_snapshot(robot)` | A newly rendered robot JPEG. Inspect the image or process it using the matching calibration. |
| `read_sensor(source_id)` | Metadata and a fresh image or occupancy estimate when available. A source ID is independent of the fleet roster. |
| `act(revision, robot, skill, params)` | A run ID, status, message, measured feedback and the next observation. Wait for this response before deciding again. |
| `cancel_skill(run_id)` | A stop request for a known run. A second client can get the ID from `observe().last_run.id` during motion. Check terminal status and quarantine. |

For example, a client can request one move and return the entire receipt to its caller.

```python
import asyncio
from rharness.client import connect

async def one_move():
    async with connect("http://127.0.0.1:8100/mcp") as client:
        state = await client.call("observe")
        if state["revision"] is None:
            raise RuntimeError("Inspect the current run and quarantine before moving")
        arm = next(r for r in state["robots"]
                   if r["online"] and any(s["name"] == "move_tool" for s in r["skills"]))
        result = await client.call("act", revision=state["revision"], robot=arm["id"],
                                   skill="move_tool", params={"x": 3.2, "y": 1.6})
        print(result)

asyncio.run(one_move())
```

**Check both the status and the measurement.** A successful move with `feedback.reached=false` has consumed a chunk. The arm's XY is the observed tool position and the vacuum's XY is its base position. Coordinates are absolute world metres. Each linear move runs at most 20 kinematic ticks, up to 2 cm per tick for `move_tool` and 5 cm for `sweep`. There is no agent-specified tick count. The brush collects marker dirt along the swept segments. The separate `suction(enabled)` operation uses the apartment's idealized single grasp or release routine. It can snap to a block within 7.8 cm and snap a release to a nearby bin. Its internal lift and alignment are outside the linear travel bounds. Check `attached` after grasp and release. A release by itself does not establish correct placement.

The motion revision changes on accepted actions, including actions stopped by the desk guard. Sensor updates have separate capture times. While moving or quarantined, the fleet returns a null revision. The server rejects overlapping requests, old revisions, unavailable capabilities, invalid parameters and out-of-workspace targets. The fleet checks the skill schema and reserves the desk. The scene checks persistent occupancy before **each** tick and before suction. If desk Wi-Fi sources are configured, each must have a fresh `occupied=false` reading at that check. Missing, stale or occupied readings stop desk work. A vacuum can still move entirely outside the desk. With no desk Wi-Fi configured, only the robot interlock applies. This is a simulation rule, unsuitable as a physical safety system.

The client keeps complete MCP results in `client.history` for the session, including image data and errors. Use `invoke` for a raw result and `image` for one JPEG. Bound the lifetime of long sessions and handle sensor images as private data. A tool error raises `ToolError` with the original result. A terminal failed action returns a receipt and may have moved. On a lost response, reconnect and observe. The client never retries motion. An uncertain stop quarantines resources. Neither an absent response nor cancellation alone confirms a stop.

## What ran

On 16 December 2026 in Hong Kong, four fresh loopback servers ran the [desk experiment](../benchmarks/interactive.py) at 40× on Apple Silicon with Python 3.12.4 and MuJoCo 3.17.0. The [machine-readable results](desk-trials.json) include package versions. All four trials ended with the cyan block inside its bin, no remaining desk dirt markers, an empty parked arm, a vacuum at the exit and all resources free.

| Block shift along X | Arm actions | Vacuum actions | Partial moves | Failed grasps | Images used | Final estimate error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| −2 cm before exposure | 10 | 25 | 14 | 0 | 1 | 9.75 mm |
| None | 10 | 25 | 14 | 0 | 1 | 9.77 mm |
| +7 cm before exposure | 9 | 25 | 13 | 0 | 1 | 6.16 mm |
| +11 cm after exposure | 12 | 25 | 14 | 1 | 2 | 8.93 mm |

In the last trial the first photo was still within its freshness window when the workpiece moved. The arm missed at the original location. A second image showed a changed position. The policy made one corrected approach, confirmed attachment and release, then parked for the vacuum.

| First observation | New observation after the miss | Evaluator's final view |
| --- | --- | --- |
| ![Cyan block in the supply tray](desk/exposure.jpg) | ![Arm at the original aim point with the cyan block to its right](desk/miss.jpg) | ![Cyan block in the bin and the desk mat clear, with living-room markers still present](desk/finish.jpg) |

The independent camera input was a rendered JPEG uploaded through the same interface used by a phone bridge. It shared the calibrated bench view. Wi-Fi clearance came from a synthetic occupancy message. Both sources were marked `simulated`. The Python policy found cyan pixels in a known tray region and intersected the camera ray with a known block-height plane. It knew the bin and mat geometry. Only the evaluator moved the block for the test and read the true position, bin containment and marker count. Error is the distance between the last visual estimate and the actual pre-grasp block centre in XY. The final view was captured solely for evaluation. The code separates observations from evaluation by interface. A trusted local Python process is not sandboxed.

These runs exercise one program and a kinematic MuJoCo fixture. They do not measure a language model, general visual reasoning, real grasp dynamics, obstacle avoidance, complete floor coverage, hardware reliability or sensor accuracy. No live phone, Wi-Fi hardware, physical robot or paid inference was used.

### Reproduce

```sh
make setup
.venv/bin/python -m benchmarks.interactive --out benchmark-results/desk-replay
.venv/bin/python -m pytest -q tests/test_interactive.py tests/test_sensor_api.py tests/test_baseline.py
```

Use a new directory for each run. The experiment writes a JSON summary, JSONL tool arguments and full receipts, agent-visible JPEGs and separate final views. It exits unsuccessfully if an expected check fails. Run IDs, timestamps and rendering can differ by platform. Negative tests cover stale revisions, invalid capabilities, outside targets, missing or occupied sources, expiry during a move, cancellation while carrying, shared-zone exclusion, and unconfirmed stops. A separate loopback check sends matching invalid requests through direct MCP and the Python client.

The [original relay study](agent-comparison.md) stays separate. Its 72 primary sessions and 12 follow-ups cover four layouts. A read-only audit of all 84 archived results found zero `get_snapshot` calls, consistent with the original prompts excluding images. Those sessions measured routing with structured state. [Compatibility tests](../tests/test_baseline.py) compare tool order, descriptions and schemas, route visibility, prompts, schedule, seeded geometry and scoring against the original condition at application commit `23a0cb8` with results at `49dbcfe`. Generated schema titles are ignored. The new trials make no claim about changes in model performance.

## Machine-checked properties

```sh
.venv/bin/python -m pytest -q tests/test_interlock.py tests/test_motion_proof.py
```

- **Desk exclusion.** The invariant is `arm parked and empty OR vacuum x <= 3.0`. The initial scene satisfies both. The [finite induction check](../tests/test_interlock.py) calls the production `check_desk` guard for every combination of the three invariant states, arm versus vacuum, target side and clearance. Of 24 cases, 11 are admitted and 13 rejected. All 17 possible abstract successors preserve the invariant, including interruption on either side of a crossing. Every permitted desk operation requires clearance at the check. The proof allows clearance to change arbitrarily between ticks. A separate witness exercises entry, exit and subsequent arm motion.
- **Motion bounds.** [Z3](../tests/test_motion_proof.py) evaluates the production `waypoint` expression on symbolic reals. Each premise must be satisfiable and each counterexample query unsatisfiable. The checks establish no overshoot, preservation of same-side membership, endpoint arrival at the last tick, and per-tick and per-call XY displacement bounds. A solver timeout or unknown result fails the check.
- **Assumptions.** The proof assumes serialized actions, accurate parked and side predicates, a guard check before every step, and linear interpolation with positive count at least distance divided by step size. The simulator computes that count by rounding up. The proof covers exact arithmetic and the abstract interlock. Tests exercise floating-point MuJoCo execution and the sensor mapping. The proof does not cover Python scheduling, floating-point error, the suction macro, physical collisions, sensor truth or eventual completion.
