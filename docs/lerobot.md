# Robot arms with LeRobot

LeRobot is Hugging Face's library for low-cost arms such as the SO-101, Koch, and OpenArm. If LeRobot can already move your arm, configure it with a JSON settings file instead of writing a custom driver. rharness turns named stations into skills.

**This connector is experimental.** On one real SO-101 watched by a third-person camera, an AI agent carried a wooden brick 7 cm across a table (see [the test](#on-a-real-arm)). The arm also stopped on task cancellation and Ctrl+C, and reconnected while raised. That covers a few runs on a single arm; the other supported arm types have only been tested against a mock driver.

**Nothing avoids obstacles.** All joints move simultaneously in a straight joint-space interpolation through anything in the way (table, tray, person, or another robot). Choose stations with clear space between them and stay close to the power switch.

## Set up

You need an arm [calibrated with LeRobot](https://huggingface.co/docs/lerobot/so101), plus Node.js 22, npm, and Make to build the console.

Install rharness in the Python environment that has LeRobot (Python 3.12 or newer):

```sh
python -m pip install -e .
make web
```

LeRobot arms use leader/follower pairs. Only the follower is needed; unplug the leader.

## Describe your arm

Start from [examples/so101_arm.json](../examples/so101_arm.json). Its joint values are placeholders, so replace every position before moving the arm.

| Setting | Meaning |
| --- | --- |
| `id`, `hardware` | Name exposed to agents, and the arm model |
| `robot` | Arm settings matching `lerobot-calibrate` (`type`, `port`, and `id`). `options` forwards additional LeRobot options |
| `stations` | Named working positions (see below) |
| `gripper` | Gripper `open` and `closed` positions (omit if there is no gripper) |
| `speed`, `approach_speed` | Fastest joint speed in units/s (defaults `20` and `10`, max `90`). `approach_speed` applies between an approach and its station |
| `tolerance` | Joint arrival tolerance (default `1`, max `2.5`) |
| `ratings` | Certifications that exempt the arm from [entry interlocks](extensions.md#a-site) |

Supported types are `so100_follower`, `so101_follower`, `koch_follower`, and `openarm_follower`.

**Units** follow LeRobot's defaults for each arm: degrees for joints on SO-100/SO-101/OpenArm, or `-100` to `100` on Koch unless `"options": {"use_degrees": true}` is set. The gripper runs from `0` to `100`, or degrees on OpenArm.

### Teach the stations

Each station defines an `at` position and usually an `approach` position just outside it, through which the arm enters and leaves. Move the arm by hand to record positions:

```sh
python -m rharness.lerobot my_arm.json
```

Each time you press Enter, the command prints the current joint readings without commanding motion. Copy each line into your file without the gripper joint. Only the `robot` block is required for this step.

- Record a home position where the arm rests on a surface, because it loses holding torque when powered off.
- Folding an arm by hand can exceed the range its motors can drive; if the command flags a joint out of range, nudge it back slightly and re-read.
- **Leave clearance around the fingers**, about 1 cm per side. Paths are not strictly straight: on an SO-101 reversing from up to down, the shoulder and elbow can lag by up to 5°, shifting the gripper sideways before descending.
- **Use separate pick and place stations** if only one finger moves (as on an SO-101). `place` leaves the part against the fixed finger, so picking at the exact same coordinates can press that finger onto the part; offset the `pick` station by about 1 cm.
- Read the gripper joint too, setting `closed` slightly above where the empty fingers meet (often nonzero).
- Distinct positions must differ by more than 3 units in at least one joint so rharness can tell them apart.

`gripper.squeeze` sets how far past a grasped object's surface the gripper targets (default `0.5`). Over-squeezing can cause small servos to overheat or trip overload protection; on one SO-101, `1` was enough to trip overload after 2 s.

Station names double as exclusive zones. Share a station name between two arms for a common tray, and give each arm its own home name. **Two arms can still collide between stations**, because zones cover only the station itself; position arms so their travel paths cannot intersect.

## Run it

Place the arm at its home position, then start rharness:

```sh
python -m rharness --arm my_arm.json
```

[Connect your agent](agents.md) and ask it to move the arm home. Supervise the first move to each station with an empty gripper.

**Move the arm home before stopping rharness.** Motors keep torque enabled when rharness exits so the arm does not drop; torque stays on until you cut power.

Repeat `--arm` to attach multiple arms, including [MoveIt 2](moveit.md) arms. Combine with other backends using flags such as `--backend lerobot --backend sim`.

## Add a third-person camera

The arm reports only its joint angles and cannot tell whether a part is present. An external fixed camera lets the agent locate the part before moving and verify placement afterward.

1. **Mount the camera firmly** with the arm, all stations, and the parts in frame, and focus it beforehand. Moving it later invalidates the pixel coordinates in step 2.
2. **Add it to a site file**, such as `my_site.json`, describing where each station appears in the image:

   ```json
   {
     "name": "Parts table",
     "sensors": [
       { "id": "scene_camera", "label": "Fixed camera above the table", "kind": "camera", "max_age_s": 20 }
     ],
     "documents": [
       {
         "id": "layout",
         "title": "Table layout",
         "text": "In the scene picture (1920 x 1080) the arm's base is at the right edge. tray_a is centered near x 950, y 540, and tray_b near x 1065, y 675. The arm can hide part of a tray. Leave all other parts where they are."
       }
     ]
   }
   ```

3. **Start rharness with both files:**

   ```sh
   python -m rharness --arm my_arm.json --site my_site.json
   ```

4. **Upload a new JPEG frame every few seconds** (at most 1 MiB):

   ```sh
   curl -X PUT http://127.0.0.1:8000/api/sensors/scene_camera/frame -H 'content-type: image/jpeg' --data-binary @scene.jpg
   ```

The agent inspects frames with `read_sensor`. Once `max_age_s` elapses without a new frame, the camera is marked stale and returns no image. Instruct the agent to check only frames captured after the move it is verifying.

rharness never uses the camera to steer or stop the arm; only the agent views it.

## What the agent can do

| Skill | Behavior |
| --- | --- |
| `move_to` | Moves to a station's approach, or to `at` if no approach is defined |
| `pick` | Opens the gripper at the approach, reaches into the station, closes the gripper, and backs out |
| `place` | Reaches into the station, opens the gripper, and backs out |

`pick` reports whether the gripper stalled on an object. That does not prove what the arm holds, so verify with a scale or camera.

## Checks and safeguards

- **Small steps.** Because LeRobot accepts only position commands, rharness leads each joint in increments no further than 10 units ahead of the measured position. If rharness is killed, the arm stops at the last commanded step.
- **Obstacle stall.** If a joint lags more than 10 units behind for 1 s, the task fails and the arm stops pushing (it pushes until then). While reaching into a station, extra trim is capped at 3 units beyond the prior target to avoid a sudden jump if the obstruction gives way.
- **Arrival.** Small servos sag under load (up to 5° on one SO-101 shoulder). rharness trims targets by up to 8 units (or 3 units beyond prior trim while reaching in) until every joint reads within `tolerance`, failing the task otherwise.
- **Stop confirmation.** LeRobot has no stop command, so rharness holds the arm at its last measured joint positions and waits up to 3.5 s for readings to settle. If motion does not stop or readings vanish, the arm and its zones are quarantined until an operator clears them. A closed gripper continues holding.
- **Initial localization.** An arm outside any defined station reserves all stations until its next move completes, moving at the slower of its two speeds. If it is positioned between an approach and its station, it backs out first.
- **Gripper opening.** A gripper that jams before opening fails the task.
- **Offline arms.** An offline arm retains its zones because it may still occupy them, until it reconnects or an operator releases them in the console.
- **Startup torque.** LeRobot's built-in `connect` briefly disables motor torque, which would drop a raised arm. rharness leaves an already-energized SO-100, SO-101, or Koch holding position. **OpenArm drops torque on startup**, so support it before connecting. An unpowered arm enables torque at its current position; if left outside calibrated limits, it moves back to the boundary by up to 8 units.

None of these safeguards replace physical guarding or a reachable power switch.

## Troubleshooting

Startup fails immediately if the settings file does not match the arm. After startup, the terminal and console event log report what the arm is waiting for:

| Message | Action |
| --- | --- |
| `needs LeRobot with support for your motors` | Install rharness in LeRobot's environment with the appropriate motor extra, such as `lerobot[feetech]` |
| `no calibration at …` | Run the printed `lerobot-calibrate` command or fix `robot.id` |
| `the motors do not have the calibration in …` | Recalibrate; the arm was calibrated with a different file |
| `cannot connect on …` | Check the port (`lerobot-find-port`), cable, and power. If one motor stops responding after overload, cycle power for a few seconds |
| `… would jump` | Support the unpowered arm and move it by hand well inside its calibrated range |
| `… only goes from … to …` | A station value exceeds motor limits; re-record that position |
| `no joint readings on …` | Check the cable and power; the arm reconnects automatically |
| `the connection was lost` | Support the OpenArm and restart rharness |
| `no value for …` | Provide a value for every joint required by that station |
| `already owned by another backend` | Another robot registered the same `id`; rename one of them |

## Tests

### On a real arm

On 27 December 2026, an AI agent moved a green brick from one marked spot on a table to another 7 cm away without disturbing the other bricks.

| Before | After |
| --- | --- |
| ![The SO-101 at home, with a green brick in front of its gripper](media/so101-before.jpg) | ![The SO-101 at home again. The green brick now stands further left, and the other bricks have not moved](media/so101-after.jpg) |

Both frames come from the third-person camera. The background around the table was blurred for this page; the agent received unblurred frames.

| Component | Configuration |
| --- | --- |
| Arm | One SO-101 follower at `speed` 15 and `approach_speed` 8 |
| Third-person camera | Fixed USB camera above the table, 1920 x 1080, updated about every 5 s |
| Gripper camera | Small camera, 640 x 480, mounted on the board visible on the arm |
| Agent | Claude Code with Claude Sonnet 5.6, restricted to rharness tools |
| Stations | `home`, plus two marked spots about 13 and 20 cm in front of the arm |

The run took 69 s including agent thinking time:

1. It inspected both cameras, located the brick, and verified the target spot was clear.
2. It called `pick`; the gripper stalled on the brick and the gripper camera confirmed it was between the fingers.
3. It called `place` at the target spot, then `move_to` `home`.
4. It compared a new third-person frame with the initial frame and reported that the brick had moved.

**This succeeded on the second attempt.** On the first try, a finger landed on top of the brick, the gripper missed it, and the arm stalled on retraction so the task failed. The agent inspected new frames, stopped, and asked for help. Afterward, finger clearance was widened and the push limit described [above](#checks-and-safeguards) was added.

**Not tested:** the same task using only the third-person camera, where the arm can occlude the object during grasping.

### In software

`tests/test_lerobot.py` requires no arm or LeRobot installation. The connector targets LeRobot 0.6.2 and was checked against the source of 0.7.1.
