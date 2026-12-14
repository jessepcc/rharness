# MuJoCo simulation

## Parcel relay

Run `make demo`. The console and MCP server observe one scene through a shared 960 × 540 camera. Each arm has its own manifest, joint telemetry and action results. All distances are in meters.

### How the handoff is chosen

The [cell configuration](../rharness/assets/relay.json) describes arm bases, link lengths, elbow branches, parking positions and station bounds. A seed samples the layout. The simulator evaluates each station against each arm's inverse kinematics and joint limits. It samples the two endpoints from pairs with disjoint sets of reachable arms. Only initial placement sets the parcel coordinates directly.

The [route solver](../rharness/delivery.py) accepts an arbitrary set of stations and online manifests. A skill declaring `effect="relocate"` offers a directed edge when its JSON schema accepts the station IDs as `source` and `target`. Excluding blocked stations yields a weighted graph. Edge weights measure geometric distance between stations, an approximation of work rather than elapsed time. The route is recalculated from the observed parcel location at dispatch.

Each edge becomes an ordinary fleet task. The workbench and parcel locks exclude competing actions. A receiving arm waits for a successful release and retreat, then checks that the parcel is still at its source before moving. A failed transfer blocks the rest of that route. A new destination operates on the current scene. Only a shuffle or restart creates a new parcel pose.

### What is measured

The controller drives three position servos on each SCARA arm. Every control step advances MuJoCo dynamics. The suction constraint can engage only after checking tool alignment. Gravity and surface contacts determine where the released parcel rests. A successful placement requires all of the following.

- No active grip and parcel speed at or below 0.01 m/s.
- The footprint lies within the target surface and the center height is within 2 mm of the expected resting height.
- MuJoCo reports contact between the target surface and the parcel.
- The active arm has cleared the station and returned to park.

The parcel stays upright with three translation axes. Suction is idealized. Arm links are visual and inertial bodies without contact-based collision avoidance. Pad blocking prevents pickup and placement at that station and permits overhead travel. This demo assumes a clear workbench, perfect pose observations and sequential access to the common workspace.

### Controls and recovery

Use `GET /api/state` to inspect `relay`. The station list includes IDs, positions, blocking flags and reach. The route is a preview from the current verified station. The active run retains the accepted sequence.

| POST endpoint | JSON body | Result |
| --- | --- | --- |
| `/api/relay/target` | `{"destination":"<station ID>"}` | Change the goal |
| `/api/relay/pad` | `{"station":"<station ID>","blocked":true}` | Close a free shared pad |
| `/api/relay/shuffle` | `{}` or `{"seed":7}` | Rebuild the workcell |
| `/api/demo` | Empty | Plan and execute the selected delivery |

Scene edits are disabled during a mission. Cancel stops the current motion and releases suction. If an arm stops away from park or the parcel is between verified stations, shuffle to recover. A quarantine requires restarting the simulator. The server rejects unreachable destinations and already-satisfied deliveries without inventing a successful transfer.

## Apartment

Run `make apartment` and select **Start demo**. The apartment profile runs one headless MuJoCo model of a living room and a shared desk workcell. Its two fixed cameras supply the workbench and room views. Each camera publishes at a 512 × 320 resolution and has fixed intrinsics and a fixed pose in the scene. Scene coordinates use meters and joint angles use radians.

| Robot | Skill | Nominal duration at 1× | Completion check |
| --- | --- | ---: | --- |
| `arm_01` | `sort_blocks` | 13 seconds | The cyan, amber, and red blocks each rest with their footprint inside the matching target bounds. |
| `vacuum_01` | `vacuum_room` with `living_room` | 11.2 seconds | All 27 dirt markers are removed and all 357 points on the zone's coverage grid have been swept. |
| `vacuum_01` | `vacuum_room` with `desk` | 6.4 seconds | All 15 dirt markers are removed, all 357 points on the coverage grid have been swept, and the vacuum has cleared the shared desk zone. |

The SCARA computes shoulder and elbow angles with planar inverse kinematics and interpolates the vertical tool slide. Gripping binds a block to the tool after a position check. The block moves with the tool until release on a clear tabletop position or in a tray. During leader control, the gripper picks up a block if the tool is close to it. Releasing near a tray uses its center, and an occupied area leaves the block attached. Returning to autonomous mode rebuilds the remaining sequence from the current tool pose and block placements when the leader has moved the arm.

The vacuum traverses a predefined raster inside the selected zone, with a turn between straight segments. Its brush footprint is a disk. A dirt marker is removed when its center enters the swept footprint. The vacuum tracks coverage over the entire segment between successive poses and verifies the grid and dirt markers at the end. It follows a fixed transit corridor and cleans only the selected zone. The desk routine parks the vacuum south of the blue mat before relinquishing the zone.

MuJoCo provides the geometry, camera rendering, world transforms, and joint state. The controller sets joint positions directly and advances kinematics with `mj_forward`. Objects use idealized suction and have no contact dynamics. Vacuum chassis motion and wheel telemetry come from the commanded path, with accelerated travel to keep the walkthrough short. The simulation assumes known object and zone locations and fixed furniture. Results validate placement and sampled coverage in this model.

Reset restores the default standby pose, vacuum dock pose, unsorted blocks, and original dirt positions. The local backend serializes model mutation and camera capture on one worker thread. Separate robot plans can advance through this shared scene independently, subject to the fleet scheduler's zone reservations.


Select **Take over** during sorting to pause autonomous control while keeping the desk reserved. Select **Record**, use the direction and gripper controls, and download the JSON demonstration. **Resume autonomy** uses the current scene. The original deadline continues during takeover. **Simulate fault** stops the arm and blocks the desk sweep while allowing the living-room sweep to finish.
