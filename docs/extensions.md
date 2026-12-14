# Extension points

## Apartment policy

A policy pairs one registered manifest with a synchronous iterator. Its steps run on the scene worker. Yield a progress fraction and a short status at each step. Verify the task before yielding a final fraction of 1.0. Raise `ValueError` for a controlled failure. Unexpected exceptions cause quarantine because the scheduler cannot confirm the stop.

This example wraps the included arm policy with a new model ID and an observation step. The same plan and client work without changes.

```python
import uvicorn

from rharness.api import create_app
from rharness.fleet import Fleet
from rharness.sim import ARM, MANIFESTS, Policy, SimBackend


def check_then_sort(scene, skill, params):
    _, joints = scene.observe(ARM)
    if not joints:
        raise ValueError("No joint telemetry")
    yield 0.0, "Joint telemetry received"
    yield from scene.plan(ARM, skill, params)


manifest = MANIFESTS[ARM].model_copy(update={"policy": "Checked IK"})
backend = SimBackend(policies=(Policy(manifest, check_then_sort),))
uvicorn.run(create_app(Fleet(backend)), host="127.0.0.1", port=8000)
```

The apartment adapter supplies a scene with exactly two bodies. Keep each step short so the other robot can advance. An out-of-process policy can use the ROS action instead. Long blocking work on the scene thread can delay both robots.

## New transport

Implement the [Backend protocol](../rharness/contracts.py) and pass it to `Fleet`. On the asyncio thread, register a validated manifest at startup and on each heartbeat, report poses and joints with `observe`, publish camera JPEGs with `frame`, and signal material changes with `change`. In a threaded adapter, schedule those calls with `loop.call_soon_threadsafe`.

For shared physical state, a backend can implement a synchronous `validate_plan(tasks)` check. The scheduler passes schema-checked tasks in dependency order immediately before accepting a mission. Raise `ValueError` to reject the whole plan. Keep this check local and free of side effects. The relay uses it to validate a continuous path for a single parcel.

Each action receives a feedback callback and a cooperative cancellation event. A terminal `Result` means the robot has stopped. Raise `StopUnconfirmed` on unknown delivery or an uncertain stop. The fleet holds the robot and zones while cancelling. The default heartbeat threshold is three seconds and the CLI cancellation grace period is four seconds. These use monotonic host time independently of the simulation clock.

The fleet accepts arbitrary robot IDs consistent with the name schema. The supplied ROS demo bridge limits discovery to the two simulated IDs and checks for a fresh MuJoCo manifest. Each ROS action server independently validates the skill and checks its own reservations.

## Events and verification

The telemetry revision changes with progress and observations. The agent cursor advances only for wake-worthy events. If the event window has rolled over, reconcile from the returned world state. Images travel separately from summaries. The local simulator captures a final JPEG after action verification. Across ROS, a result can carry an image URI. If absent, the harness preserves the latest received camera frame, which can lag the result.
