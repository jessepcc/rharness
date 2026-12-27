# Extension points

Arms running [MoveIt 2](moveit.md) or [LeRobot](lerobot.md) only need a JSON settings file.

## A robot in Python

[examples/custom_robot.py](../examples/custom_robot.py) is a complete example backend. Three methods are required:

| Method | Responsibility |
| --- | --- |
| `start(fleet)` | Call `fleet.register(manifest)` and repeat it at least every 3 seconds; silent robots are marked offline |
| `execute(robot, skill, params, timeout_s, feedback, cancel)` | Perform the skill and return a `Result` only once the robot is standing still; raise `StopUnconfirmed` if stop status cannot be verified |
| `close()` | Release hardware resources |

Report state as it changes with `fleet.observe(robot, pose=..., joints=..., occupied_zones=...)`, `fleet.frame(robot, camera, jpeg)`, and `fleet.set_entities(entities, namespace=...)`.

`Result` carries evidence for the agent: a `summary`, structured `data`, and one JPEG `image`.

Four optional methods extend a backend:

| Method | Purpose |
| --- | --- |
| `validate_plan(tasks)` | Reject tasks the backend cannot perform before any motion starts |
| `capture(robot, camera)` | Render an image on demand |
| `telemetry()` | Expose operator-console data that agents must not see |
| `install_routes(app, fleet, controls)` | Register backend-specific operator HTTP endpoints |

Run it with `--backend your_module:YourBackend`. Repeat `--backend` to combine several sources in one fleet. A robot ID belongs to the first backend that registers it.

### Skills

A `Skill` declares a closed JSON Schema for its parameters; the agent sees it and the harness enforces it. Declare occupied areas with `zones`, or point `zone_param` at the parameter holding the zone name. The harness keeps other robots out while the skill runs and while the robot reports occupying that zone.

Write skill descriptions for the agent: explain what the skill measures, what state it leaves behind, and when it fails.

## A site

A site file defines zones, sensors, interlocks, and documents using the `Site` model in [rharness/site.py](../rharness/site.py). See [examples/site.json](../examples/site.json) and pass it with `--site`.

- **Sensors** have a unit, a maximum age, and optional alarm limits. Crossing a limit wakes the agent.
- **Interlocks** close a zone until at least one listed sensor is fresh and every sensor's last reading is below `below`. A high reading keeps the zone closed even after it expires, until the same sensor reads below the reopen threshold (20% below a positive limit, 20% further below a negative limit, or strictly below 0 when the limit is 0). If that sensor fails, repair it or remove it from the site file. A robot whose `ratings` include the interlock's `exempt` value may enter anyway.
- **Documents** are text records for the agent, such as drawings, permits, and shift logs.

Send readings over HTTP:

```sh
curl -X PUT http://127.0.0.1:8000/api/sensors/press_temp/reading -H 'content-type: application/json' -d '{"value": 41.5}'
```

Send JPEG camera frames with `PUT /api/sensors/<id>/frame`.

## A different incident

`rharness/sim` holds the gas site: `plant.py` defines process physics and incident generation, `robots.py` implements robot skills, `world.py` builds the MuJoCo scene, and `incident.py` formats what the agent sees. Pass `--seed` to reproduce an incident.

## Quarantine

If a robot cannot confirm that it stopped, the harness locks the robot and its zones. After inspecting the robot, an operator clears quarantine in the console or via `POST /api/robots/<id>/quarantine/clear`.

An offline robot keeps the zones it last reported because it may still occupy them. Those zones are freed when the robot reports again, or when an operator releases them in the console or via `POST /api/robots/<id>/zones/release`.
