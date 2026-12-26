# Extension points

An arm that runs [MoveIt 2](moveit.md) or [LeRobot](lerobot.md) needs only a settings file.

## A robot in Python

[examples/custom_robot.py](../examples/custom_robot.py) is a complete robot. A backend has three methods:

| Method | Must |
| --- | --- |
| `start(fleet)` | Call `fleet.register(manifest)`, and repeat it at least every 3 seconds. A robot that goes quiet is marked offline |
| `execute(robot, skill, params, timeout_s, feedback, cancel)` | Do the work and return a `Result` only once the robot is standing still. Raise `StopUnconfirmed` if you cannot tell |
| `close()` | Release the hardware |

Report state as it changes with `fleet.observe(robot, pose=..., joints=..., occupied_zones=...)`, `fleet.frame(robot, camera, jpeg)` and `fleet.set_entities(entities, namespace=...)`.

`Result` carries evidence for the agent: a `summary`, structured `data` and one JPEG `image`.

Four optional methods add more:

| Method | For |
| --- | --- |
| `validate_plan(tasks)` | Rejecting what your robots cannot do, before anything moves |
| `capture(robot, camera)` | Rendering an image when somebody asks |
| `telemetry()` | Data for the console that agents must not see |
| `install_routes(app, fleet, controls)` | Your own operator endpoints |

Run it with `--backend your_module:YourBackend`. Repeat `--backend` to join several sources in one fleet. A robot ID belongs to the first backend that registers it.

### Skills

A `Skill` has a closed JSON Schema for its parameters. The agent sees it, and the harness enforces it. Name the areas a skill occupies with `zones`, or point `zone_param` at the parameter that holds the area. The harness then keeps other robots out while the skill runs, and while the robot reports that it is still inside.

Write descriptions for the agent. Say what the skill measures, what it leaves behind and when it fails.

## A site

A site file describes a place, using the `Site` model in [rharness/site.py](../rharness/site.py). [examples/site.json](../examples/site.json) is a small one. Pass it with `--site`.

- **Sensors** have a unit, a maximum age and optional alarm limits. Crossing a limit wakes the agent.
- **Interlocks** close a zone until at least one of the listed sensors is fresh and the last reading of every one is below the limit. A high reading keeps the zone closed even after it expires, until the same sensor reads below 80% of the limit. If that sensor has failed, repair it or take it out of the site file. A robot whose `ratings` include the interlock's `exempt` value may enter anyway.
- **Documents** are text for the agent, such as drawings, permits and logs.

Send readings over HTTP:

```sh
curl -X PUT http://127.0.0.1:8000/api/sensors/press_temp/reading -H 'content-type: application/json' -d '{"value": 41.5}'
```

A camera takes a JPEG body at `PUT /api/sensors/<id>/frame`.

## A different incident

`rharness/sim` holds the gas site. `plant.py` is the process physics and the incident generator, `robots.py` the robot skills, `world.py` the MuJoCo scene and `incident.py` what the agent is told. `--seed` repeats one incident.

## Quarantine

If a robot cannot confirm that it stopped, the harness locks the robot and its zones. After checking the robot, a person clears it in the console or with `POST /api/robots/<id>/quarantine/clear`.

A robot that goes offline keeps the zones that it last reported, because it may still stand in them. They become free when it reports again, or when a person who has checked releases them in the console or with `POST /api/robots/<id>/zones/release`.
