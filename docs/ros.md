# ROS 2 Jazzy

The ROS profile runs the MuJoCo apartment in a separate process. The harness subscribes to S1 discovery and telemetry and sends actions through ROS 2. Both profiles use the same virtual policies and scene.

## Build and launch

Use Ubuntu 24.04 with ROS 2 Jazzy and Python 3.12. Configure the Jazzy apt repository first. [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

Install the dependencies and build from the repository root.

```bash
sudo apt-get install python3-venv python3-colcon-common-extensions \
  ros-jazzy-ros-base ros-jazzy-tf2-ros-py libegl1 libgl1-mesa-dri
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -e '.[sim,test]'
cd ros2
python "$(command -v colcon)" build --packages-up-to rharness_demo
source install/setup.bash
cd ..
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1
ros2 launch rharness_demo demo.launch.py
```

Run the launch once per ROS domain. In a second terminal from the repository root, use the same DDS settings and start the harness.

```bash
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source ros2/install/setup.bash
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
make web
python -m rharness --backend ros
```

For an individual skill, call the action directly from a terminal with the overlay sourced and the same DDS settings.

```bash
ros2 action send_goal --feedback /vacuum_01/execute_skill \
  rharness_interfaces/action/ExecuteSkill \
  '{skill_name: vacuum_room, params_json: "{\"room\": \"living_room\"}", timeout_s: 60.0}'
```

## Transport

The demo publishes under `/arm_01` and `/vacuum_01`. Keep the demo in a local DDS domain. The harness requires one of these IDs and a fresh `MuJoCo` manifest before sending goals.

| Name | Interface | Contents |
| --- | --- | --- |
| `/<id>/s1_manifest` | `std_msgs/msg/String` | Transient-local, reliable JSON manifest with `id`, `hardware`, `policy`, `mode`, `skills`, `cameras`, `heartbeat_unix_s`, and `status` (`ready` or `busy`). Skill entries describe their closed parameter schemas and required zones. |
| `/<id>/execute_skill` | `rharness_interfaces/action/ExecuteSkill` | Goal fields `skill_name`, `params_json`, and `timeout_s`. Feedback fields `progress` (0 to 1) and `status`. Result fields `success`, `summary`, and `image_uri`. |
| `/<id>/joint_states` | `sensor_msgs/msg/JointState` | Simulated joint positions. |
| `/<id>/camera_3p/image_raw` | `sensor_msgs/msg/Image` | RGB8 stream from the robot's simulated third-person camera. Use sensor-data QoS for the camera and joint streams. |
| `/<id>/camera_3p/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera intrinsics with the same frame ID and stamp as its image. |
| `/tf` and `/tf_static` | `tf2_msgs/msg/TFMessage` | Dynamic `world` → `<id>/base_link` transforms and fixed `world` → `<id>/camera_3p_optical_frame` transforms. |
| `/clock` | `rosgraph_msgs/msg/Clock` | Shared scene clock. Set `use_sim_time` on visualization nodes for matching timestamps. |
| `/rharness/environment_changed` | `std_msgs/msg/String` | Scene events forwarded to the harness when the simulator emits a change. |

The action server validates skills and parameters and reserves the robot and required zones before simulation begins. Cancellation is cooperative. The server sends a cancelled terminal result after the simulated skill stops. The harness keeps the robot and its zones reserved if it loses terminal confirmation.

## Integration test

Source the underlay and built overlay and activate the Python environment as above. Stop any existing demo on domain 81. The test starts its own headless ROS server, checks discovery, calibration, scene clock and TF, then invokes rejected, cancelled and successful actions through the real ROS transport.

```bash
python -c 'import rclpy, rharness_demo.node; from rharness_interfaces.action import ExecuteSkill'
ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python -m pytest -q tests/test_ros_e2e.py
```
