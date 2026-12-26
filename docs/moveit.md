# Robot arms with MoveIt 2

If your arm already runs under MoveIt 2, you need a settings file, not a driver. rharness turns the places that you name into skills. MoveIt plans the paths.

You need ROS 2 Jazzy, a MoveIt configuration that can already move your arm, and Node.js 22, npm and Make to build the console.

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
| `id`, `hardware` | The name that agents use, and the model |
| `group` | The MoveIt planning group that moves the arm |
| `stations` | The places it works at. See below |
| `gripper` | Its `GripperCommand` action, the `open` and `closed` positions in that action's units, and `max_effort`. Leave it out if there is no gripper |
| `speed`, `approach_speed` | Fractions of the limits in your MoveIt configuration. Both are 0.1 unless you set them. The second applies between an approach and its station |
| `planner`, `approach_planner` | `pipeline/planner`, such as `pilz_industrial_motion_planner/LIN` for a straight line. MoveIt's default unless you set them |
| `planning_time_s` | The longest that MoveIt may plan, up to 2.5 s |
| `namespace` | The ROS namespace of the arm's own MoveIt, such as `/left`. Every arm needs its own. It does not change the gripper's `action`, so write that one in full |
| `ratings` | Certifications that exempt it from [entry rules](extensions.md#a-site) |

A station has an `at` position and usually an `approach`, a safe position just outside it. The arm enters and leaves through the approach. Each position is one of MoveIt's named states, or a value for every joint in the group. To teach one, move the arm there and read its joints:

```sh
ros2 topic echo --once /joint_states
```

Station names are also zones, and only one robot may be in a zone. Give two arms the same name for a tray that they share, and different names for their home positions. A [site file](extensions.md#a-site) can add sensors and entry rules for the same names.

**Two arms can hit each other between stations.** A zone covers only the station, not the way there, and neither MoveIt knows where the other arm is. Place the arms so that their paths cannot cross, or add each arm to the other's planning scene.

Repeat `--arm` for more arms. To join them with other robots, add `--backend moveit --backend sim`, for example.

## What the agent can do

| Skill | The arm |
| --- | --- |
| `move_to` | Goes to a station's approach, or to the station itself if it has none |
| `pick` | Opens the gripper at the approach, reaches in, closes the gripper and backs out |
| `place` | Reaches in, opens the gripper and backs out |

`pick` reports whether the gripper stopped on something. That does not prove what it holds, so let the agent check with a scale or a camera.

## What is checked

- **Arrival.** Every joint must read within 0.01 rad of the target, or 5 mm for a sliding joint. A success report from MoveIt is not enough.
- **A stop.** After a cancel or a failure, the joint readings must stop changing. If they do not within 3.5 s, the arm and its zones are locked until a person clears them.
- **Where the arm is.** An arm that is at none of its stations, such as one moved by hand, holds all of them until its next move ends. It makes that move at the slower of its two speeds. If it stands between an approach and its station, it backs out first.
- **An open gripper.** A gripper that jams before it opens fails the task, even if its controller reports success.
- **An offline arm.** It keeps its zones, because it may still stand in them, until it reports again or a person releases them in the console.
- **Collision checks.** Some MoveIt planners ignore obstacles, and rely on the `ValidateSolution` adapter to reject a bad path. An arm whose pipeline lacks it stays offline. This is checked again before every task.

MoveIt avoids only the obstacles in its planning scene, so add your table, walls and trays there. If rharness itself is killed, MoveIt finishes the move in progress. None of this replaces the arm's own force limits, a guard or an emergency stop. Start slowly, with an empty gripper.

## If the arm does not come online

The terminal and the console's event log say what it is waiting for.

| Message | Do this |
| --- | --- |
| `no MoveIt at …/move_action` | Start your MoveIt launch file. Check `namespace` and `ROS_DOMAIN_ID` |
| `no robot description` | Run `robot_state_publisher`, which publishes it |
| `no fresh joint positions` | Check that the arm's driver publishes `joint_states` with every joint of the group in one message |
| `no gripper at …` | Check `action` against `ros2 action list` |
| `does not check its paths for collisions` | Add the adapter it names to that pipeline's `response_adapters` in your MoveIt configuration |
| `no value for …` | Give every position a value for each joint it names |
| `already owned by another backend` | Another robot has the same `id`. Change one of them |

`MoveIt reported control failed` during a task means that the arm's controller is not running or did not follow the path.

## Test

`tests/test_moveit.py` needs no ROS. With the packages above, `python -m pytest tests/test_moveit_e2e.py` runs a simulated Panda under the real MoveIt: a transfer, cancels, obstacles and a lost MoveIt. It uses its own `ROS_DOMAIN_ID` on this computer only, so it cannot reach a real arm. It has not been run on a real arm.
