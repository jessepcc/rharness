# MuJoCo simulation

## Parcel relay

Run `make demo`. The relay steps MuJoCo dynamics, so the parcel falls, settles and makes contact under simulated physics. Suction is idealized: an equality constraint attaches the parcel once the cup is within 4 mm of the lid and releases it at the target. A transfer counts only when the checks below pass. The relay publishes one shared 960 × 540 camera, per-arm manifests with IK-derived reachable stations, and shared world `entities` (`parcel` plus each `station` with `blocked`, `reachable_by`, and `is_destination`).

There is no built-in route solver or preview. An external agent reads `list_robots` and `get_world_state`, constructs a contiguous `carry` task chain, validates it with `validate_plan`, and dispatches via `dispatch_plan`.

Operator HTTP controls:

| POST endpoint | JSON body | Result |
| --- | --- | --- |
| `/api/relay/target` | `{"destination":"<station ID>"}` | Change the goal |
| `/api/relay/pad` | `{"station":"<station ID>","blocked":true}` | Block or unblock a free shared pad |
| `/api/relay/shuffle` | `{}` or `{"seed":7}` | Rebuild the workcell |
| `/api/robots/<id>/quarantine/clear` | Empty | Clear quarantine after confirming the robot stopped |

A successful transfer requires no active grip, parcel speed ≤ 0.01 m/s, footprint inside the target surface, contact with the target surface, and arm returned to park. If an arm stops away from park, it reports `workbench` in `occupied_zones` and blocks new transfers until the scene is shuffled.

## Apartment

Run `make apartment`. The apartment exposes `arm_01` (`sort_blocks`) and `vacuum_01` (`vacuum_room`), two 512 × 320 cameras, `occupied_zones`, and `entities` for the three blocks (`cyan_block`, `amber_block`, `red_block`) and both debris zones (`debris_living_room`, `debris_desk`).

The apartment is kinematic. It sets the robots' joints directly, carries each block as a mocap body and never steps dynamics. Its completion checks confirm that the scripted motion reached its targets. They do not test contact or settling, which the relay does.

| Robot | Skill | Motion time (1×) | Completion check |
| --- | --- | ---: | --- |
| `arm_01` | `sort_blocks` | 13 s | All three blocks rest inside matching targets. |
| `vacuum_01` | `vacuum_room` (`living_room`) | 11.2 s | All 27 dirt markers cleared and full grid swept. |
| `vacuum_01` | `vacuum_room` (`desk`) | 6.4 s | All 15 dirt markers cleared, full grid swept, vacuum clear of desk. |

`list_robots` advertises one `nominal_duration_s` per skill: 13 s for `sort_blocks` and 10 s for `vacuum_room` in either room.

Operator controls:
- **Reset scene:** `POST /api/sim/reset` (idle, autonomous, unquarantined only).
- **Take over / Record / Leader / Resume autonomy / Simulate fault:** `/api/robots/arm_01/...`.
- **Clear quarantine:** `POST /api/robots/<id>/quarantine/clear`.
