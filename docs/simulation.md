# MuJoCo simulation

The default local backend runs one headless MuJoCo model of a living room and a shared desk workcell. Its two fixed cameras supply the workbench and room views. Each camera publishes at a 512 × 320 resolution and has fixed intrinsics and a fixed pose in the scene. Scene coordinates use meters and joint angles use radians.

| Robot | Skill | Nominal duration at 1× | Completion check |
| --- | --- | ---: | --- |
| `arm_01` | `sort_blocks` | 13 seconds | The cyan, amber, and red blocks each rest with their footprint inside the matching target bounds. |
| `vacuum_01` | `vacuum_room` with `living_room` | 11.2 seconds | All 27 dirt markers are removed and all 357 points on the zone's coverage grid have been swept. |
| `vacuum_01` | `vacuum_room` with `desk` | 6.4 seconds | All 15 dirt markers are removed, all 357 points on the coverage grid have been swept, and the vacuum has cleared the shared desk zone. |

The SCARA computes shoulder and elbow angles with planar inverse kinematics and interpolates the vertical tool slide. Gripping binds a block to the tool after a position check. The block moves with the tool until release on a clear tabletop position or in a tray. During leader control, the gripper picks up a block if the tool is close to it. Releasing near a tray uses its center, and an occupied area leaves the block attached. Returning to autonomous mode rebuilds the remaining sequence from the current tool pose and block placements when the leader has moved the arm.

The vacuum traverses a predefined raster inside the selected zone, with a turn between straight segments. Its brush footprint is a disk. A dirt marker is removed when its center enters the swept footprint. The vacuum tracks coverage over the entire segment between successive poses and verifies the grid and dirt markers at the end. It follows a fixed transit corridor and cleans only the selected zone. The desk routine parks the vacuum south of the blue mat before relinquishing the zone.

MuJoCo provides the geometry, camera rendering, world transforms, and joint state. The controller sets joint positions directly and advances kinematics with `mj_forward`. Objects use idealized suction and have no contact dynamics. Vacuum chassis motion and wheel telemetry come from the commanded path, with accelerated travel to keep the walkthrough short. The simulation assumes known object and zone locations and fixed furniture. Results validate placement and sampled coverage in this model.

Reset restores the default standby pose, vacuum dock pose, unsorted blocks, and original dirt positions. The local backend serializes model mutation and camera capture on one worker thread. Separate robot plans can advance through this shared scene independently, subject to the fleet scheduler's zone reservations.
