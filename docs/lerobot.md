# Robot arms with LeRobot

LeRobot is Hugging Face's software for low-cost arms, such as the SO-101, the Koch and the OpenArm. If LeRobot can already move your arm, you need a settings file here, not a driver. rharness turns the places that you name into skills.

**This connector is experimental.** On one real SO-101, watched by a third-person camera, an AI agent has used it to carry a wooden brick 7 cm across a table. See [the test](#on-a-real-arm). The arm also stopped when a task was cancelled and on Ctrl+C, and started again while raised. That is a few runs on one arm. The other arms have only been tested in software, with a stand-in.

**Nothing avoids obstacles.** All joints move at once, straight to their new values, through whatever is in the way: the table, a tray, a person or another robot. Choose stations with clear space between them, and stay close to the power switch.

## Set up

You need an arm that you have [calibrated with LeRobot](https://huggingface.co/docs/lerobot/so101), and Node.js 22, npm and Make to build the console.

Install rharness in the Python environment that has LeRobot, which must be Python 3.12 or newer:

```sh
python -m pip install -e .
make web
```

LeRobot's arms are leader and follower pairs. Only the follower is needed. Unplug the leader.

## Describe your arm

Start from [examples/so101_arm.json](../examples/so101_arm.json). Its positions are made up, so replace every one before the arm moves.

| Setting | Meaning |
| --- | --- |
| `id`, `hardware` | The name that agents use, and the model |
| `robot` | The arm as LeRobot knows it: the `type`, `port` and `id` that you gave to `lerobot-calibrate`. `options` passes on any of LeRobot's other settings for it |
| `stations` | The places it works at. See below |
| `gripper` | Its `open` and `closed` positions. Leave it out if there is no gripper |
| `speed`, `approach_speed` | How fast the fastest joint moves, in units per second: 20 and 10 unless you set them, and at most 90. The second applies between an approach and its station |
| `tolerance` | How close every joint must be to have arrived: 1 unit, or up to 2.5 |
| `ratings` | Certifications that exempt it from [entry rules](extensions.md#a-site) |

The types are `so100_follower`, `so101_follower`, `koch_follower` and `openarm_follower`.

**Units** are the ones LeRobot uses for your arm. Joints are in degrees, except on a Koch, where they run from -100 to 100 unless you set `"options": {"use_degrees": true}`. The gripper runs from 0 to 100, or in degrees on an OpenArm.

### Teach the stations

A station has an `at` position and usually an `approach`, a safe position just outside it. The arm enters and leaves through the approach. To read positions, move the arm by hand:

```sh
python -m rharness.lerobot my_arm.json
```

This prints the joints each time you press Enter, and never moves the arm. Copy each line into the file, without the gripper. The file needs only `robot` for this, so you can start with that.

- Teach a home position where the arm rests on something, because it goes limp when it loses power.
- An arm that you fold by hand can go a few degrees further than its motors can drive it. The command then says which joint. Move it back a little and read it again.
- **Leave room around the fingers**, about 1 cm on each side of the part. The way in is not a straight line: when an SO-101 turns from going up to going down, its shoulder and elbow start up to 5° late, so the hand can move sideways before it goes down.
- **Pick and place at different stations** if only one finger moves, as on an SO-101. `place` leaves the part touching the fixed finger, so a `pick` from the same station can land that finger on the part. Teach a second station for `pick`, about 1 cm to the side.
- Read the gripper too. Set `closed` just above the value where the empty fingers meet, which is often not 0.
- Two positions must differ by more than 3 units in at least one joint, or rharness could not tell them apart.

`squeeze` in `gripper` is how far past an object's surface the gripper aims while it holds it, 0.5 unless you set it. A small servo that squeezes harder can overheat or give up. On one SO-101, 1 was already enough to trip its overload protection after 2 s.

Station names are also zones, and only one robot may be in a zone. Give two arms the same name for a tray that they share, and different names for their home positions. **Two arms can hit each other between stations**, because a zone covers only the station. Place them so that their paths cannot cross.

## Run it

Put the arm in its home position, then:

```sh
python -m rharness --arm my_arm.json
```

[Connect your agent](agents.md) and ask it to move the arm home. Watch the first move to each station with an empty gripper.

**Before you stop rharness, send the arm home.** The motors keep holding when rharness stops, so the arm does not drop. They stay on until you cut the power.

Repeat `--arm` for more arms, also for ones that run [MoveIt 2](moveit.md). To join them with other robots, add `--backend lerobot --backend sim`, for example.

## Add a third-person camera

The arm only knows its own joints. It cannot see whether a part is there. A camera that looks at the whole table from outside lets the agent find the part first and check the result afterwards.

1. **Fix the camera in place** so that the arm, every station and all the parts are in view. Focus it before you go on. If it moves later, the positions in step 2 are wrong.
2. **Describe it in a site file**, such as `my_site.json`. The document tells the agent where your stations are in the picture:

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
         "text": "In the scene picture (1920 x 1080) the arm's base is at the right edge. tray_a is centred near x 950, y 540, and tray_b near x 1065, y 675. The arm can hide part of a tray. Leave all other parts where they are."
       }
     ]
   }
   ```

3. **Start rharness with both files:**

   ```sh
   python -m rharness --arm my_arm.json --site my_site.json
   ```

4. **Send a new picture every few seconds**, as a JPEG of at most 1 MiB. Any program that can save one from your camera will do:

   ```sh
   curl -X PUT http://127.0.0.1:8000/api/sensors/scene_camera/frame -H 'content-type: image/jpeg' --data-binary @scene.jpg
   ```

The agent looks with `read_sensor`. After `max_age_s` without a new picture, the camera counts as stale and the agent gets no picture. Ask the agent to use only pictures taken after the move that they should show.

rharness does not use the camera to steer or stop the arm. Only the agent looks at it.

## What the agent can do

| Skill | The arm |
| --- | --- |
| `move_to` | Goes to a station's approach, or to the station itself if it has none |
| `pick` | Opens the gripper at the approach, reaches in, closes the gripper and backs out |
| `place` | Reaches in, opens the gripper and backs out |

`pick` reports whether the gripper stopped on something. That does not prove what it holds, so let the agent check with a scale or a camera.

## What is checked

- **Small steps.** LeRobot only passes positions to the motors. So rharness leads each joint in small steps, never more than 10 units ahead of where it measures. If rharness is killed, the arm stops at the last step.
- **Something in the way.** If a joint stays more than 10 units behind for 1 s, the task fails and the arm stops pushing. It does push until then. While it reaches into a station it pushes at most 3 units past its target, because it jumps that far if the thing gives way.
- **Arrival.** Small servos stop short under load, by up to 5° on the shoulder of one SO-101. rharness corrects by up to 8 units, or by 3 more than before while it reaches into a station, until every joint reads within `tolerance`. If that is not enough, the task fails.
- **A stop.** LeRobot has no stop command, so rharness holds the arm where its joints read, and then waits until the readings stop changing. If they do not within 3.5 s, or there are no readings, the arm and its zones are locked until a person clears them. A gripper that holds something keeps holding it.
- **Where the arm is.** An arm that is at none of its stations holds all of them until its next move ends. It makes that move at the slower of its two speeds. If it stands between an approach and its station, it backs out first.
- **An open gripper.** A gripper that jams before it opens fails the task.
- **An offline arm.** It keeps its zones, because it may still stand in them, until it reports again or a person releases them in the console.
- **Connecting.** LeRobot's own way to connect lets go of the arm for a moment, so a raised arm would drop. rharness leaves an SO-100, SO-101 or Koch that already holds itself up as it is. **An OpenArm is let go when rharness starts**, so support it. A limp arm is switched on where it lies. If you left it outside the range of its calibration, it moves back to the edge, by up to 8 units.

None of this replaces a guard or a power switch in reach.

## If the arm does not come online

If the settings do not fit the arm, rharness says so and does not start. After that, the terminal and the console's event log say what the arm is waiting for.

| Message | Do this |
| --- | --- |
| `needs LeRobot with support for your motors` | Install rharness in LeRobot's environment, with LeRobot's extra for your motors, such as `lerobot[feetech]` |
| `no calibration at …` | Run the command that it gives, or correct `robot.id` |
| `the motors do not have the calibration in …` | Calibrate again. The arm was calibrated with another file |
| `cannot connect on …` | Check the port with `lerobot-find-port`, the cable and the power. If one motor is missing, cut the power for a few seconds, because an overloaded gripper stops answering |
| `… would jump` | Move the arm by hand to well within its range. It is limp, so support it |
| `… only goes from … to …` | A position in your file is outside what the motors can reach. Teach it again |
| `no joint readings on …` | Check the cable and the power. The arm comes back by itself |
| `the connection was lost` | Support the OpenArm and restart rharness |
| `no value for …` | Give every position a value for each joint it names |
| `already owned by another backend` | Another robot has the same `id`. Change one of them |

## Test

### On a real arm

On 27 December 2026, an AI agent moved a green brick from one marked place on a table to another, 7 cm away, and left the other bricks alone.

| Before | After |
| --- | --- |
| ![The SO-101 at home, with a green brick in front of its gripper](media/so101-before.jpg) | ![The SO-101 at home again. The green brick now stands further left, and the other bricks have not moved](media/so101-after.jpg) |

Both pictures come from the third-person camera. The room around the table was blurred for this page. The agent saw the pictures without the blur.

| Part of the test | What was used |
| --- | --- |
| Arm | One SO-101 follower, at `speed` 15 and `approach_speed` 8 |
| Third-person camera | One USB camera fixed above the table, 1920 x 1080, with a new picture about every 5 s |
| Gripper camera | A small one, 640 x 480, on the board that you can see on the arm |
| Agent | Claude Code with Claude Sonnet 5.6, and no tools except rharness's |
| Stations | `home`, and two marked places about 13 and 20 cm in front of the arm |

The run took 69 s, including the time the agent spent thinking:

1. It looked through both cameras, found the brick at one place and saw that the other was free.
2. It called `pick`. The gripper stopped on something, and the gripper camera showed the brick between the fingers.
3. It called `place` at the other place, then `move_to` home.
4. It compared a new third-person picture with the first one, and reported that the brick had moved.

**This was the second try.** In the first, a finger landed on the brick, the gripper missed it, and the arm got held on its way out, so the task failed. The agent looked at new pictures, stopped and asked for help. After that, the stations got more room around the fingers, and rharness got the limit on pushing described [above](#what-is-checked).

**Not tested:** the same task with the third-person camera alone. Without a gripper camera, the agent has to judge the grip from a picture in which the arm can hide the part.

### In software

`tests/test_lerobot.py` needs no arm and no LeRobot. The connector was written for LeRobot 0.6.2, and compared with the source of 0.7.1.
