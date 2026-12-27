# Robot arms with MoveIt 2

Configure an arm that already runs MoveIt 2 with a JSON settings file instead of writing a custom driver. rharness turns named stations into skills, while MoveIt plans the paths.

Requirements: ROS 2 Jazzy, a MoveIt configuration that can already move your arm, and Node.js 22, npm, and Make to build the console.

## Try it with a simulated arm

On Ubuntu 24.04 with ROS 2 Jazzy:

```sh
sudo apt-get install python3-venv ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners \
  ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-configs-utils \
  ros-jazzy-moveit-resources-panda-moveit-config ros-jazzy-ros2-control ros-jazzy-ros2-controllers
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -e .
make web
ros2 launch examples/panda.launch.py
```

In a second terminal:

```sh
source /opt/ros/jazzy/setup.bash
.venv/bin/python -m rharness --arm examples/panda_arm.json
```

[Connect your agent](agents.md) and ask it to move the part from tray A to tray B.

## Describe your arm

Start from [examples/panda_arm.json](../examples/panda_arm.json).

| Setting | Meaning |
| --- | --- |
| `id`, `hardware` | Name exposed to agents, and the arm model |
| `group` | MoveIt planning group that moves the arm |
| `stations` | Named working positions (see below) |
| `gripper` | Its `GripperCommand` action, `open` and `closed` positions in that action's units, and `max_effort` (omit if there is no gripper) |
| `speed`, `approach_speed` | Fractions of the limits in your MoveIt configuration (default `0.1`). `approach_speed` applies between an approach and its station |
| `planner`, `approach_planner` | `pipeline/planner`, such as `pilz_industrial_motion_planner/LIN` for a straight line (MoveIt's default when omitted) |
| `planning_time_s` | Maximum MoveIt planning time, up to `2.5` s |
| `namespace` | ROS namespace of the arm's MoveIt instance, such as `/left`. Each arm requires its own. This does not prefix the gripper's `action`, so specify that path in full |
| `ratings` | Certifications that exempt the arm from [entry interlocks](extensions.md#a-site) |

A station has an `at` position and usually an `approach`, a safe position just outside it through which the arm enters and leaves. Each position is either a MoveIt named state or a map containing a value for every joint in the group. To record one, move the arm there and read its joints:

```sh
ros2 topic echo --once /joint_states
```

Station names double as exclusive zones, so only one robot may occupy a station at a time. Give two arms the same station name for a shared tray, and distinct names for their home positions. A [site file](extensions.md#a-site) can attach sensors and entry interlocks to the same names.

**Two arms can collide between stations.** Zones cover each station rather than the paths between them, and separate MoveIt instances do not know each other's arm positions. Position the arms so their paths cannot cross, or add each arm to the other's planning scene.

Repeat `--arm` to attach multiple arms. To combine them with other backends, pass flags such as `--backend moveit --backend sim`.

## What the agent can do

| Skill | Behavior |
| --- | --- |
| `move_to` | Moves to a station's approach, or to `at` if no approach is defined |
| `pick` | Opens the gripper at the approach, reaches into the station, closes the gripper, and backs out |
| `place` | Reaches into the station, opens the gripper, and backs out |

`pick` reports whether the gripper stalled on an object. That does not prove what the arm holds, so verify with a scale or camera.

## Checks and safeguards

- **Arrival.** Every joint must read within 0.01 rad of its target (5 mm for a prismatic joint). MoveIt's success status alone is not accepted.
- **Stop confirmation.** After a cancel or failure, joint readings must stop changing within 3.5 s; otherwise the arm and its zones are quarantined until an operator clears them.
- **Initial localization.** An arm outside any defined station (such as one moved by hand) reserves all of its stations until its next move finishes, and performs that move at the slower of its two speeds. If it is positioned between an approach and its station, it backs out first.
- **Gripper opening.** A gripper that jams before opening fails the task, even if its controller reports success.
- **Offline arms.** An offline arm retains its zones because it may still occupy them, until it reconnects or an operator releases them in the console.
- **Collision checking.** Some MoveIt planners ignore obstacles and rely on the `ValidateSolution` response adapter to reject colliding paths. An arm whose pipeline lacks it stays offline, and this requirement is re-checked before every task.

MoveIt avoids only the obstacles present in its planning scene, so include your table, walls, and trays there. If rharness is killed, MoveIt finishes the motion in progress. None of these checks replace hardware force limits, guarding, or an emergency stop. Start slowly with an empty gripper.

## Troubleshooting

Startup fails immediately if the settings file does not match the arm. After startup, the terminal and console event log report what the arm is waiting for:

| Message | Action |
| --- | --- |
| `no MoveIt at …/move_action` | Start your MoveIt launch file and check `namespace` and `ROS_DOMAIN_ID` |
| `no robot description` | Start `robot_state_publisher` so `/robot_description` is published |
| `no fresh joint positions` | Confirm the driver publishes `joint_states` with every joint in the group in a single message |
| `no gripper at …` | Check `action` against `ros2 action list` |
| `does not check its paths for collisions` | Add the named adapter to that pipeline's `response_adapters` in your MoveIt configuration |
| `no value for …` | Provide a value for every joint required by that station |
| `already owned by another backend` | Another robot registered the same `id`; rename one of them |

`MoveIt reported control failed` during a task means the arm's controller is not running or failed to track the trajectory.

## Tests

`tests/test_moveit.py` runs without ROS. With the packages listed above, `python -m pytest tests/test_moveit_e2e.py` exercises a simulated Panda under MoveIt (transfer, cancels, obstacles, and MoveIt restarts) on a localhost-only `ROS_DOMAIN_ID`; this connector has not been tested on a physical arm.
