# ROS 2 Jazzy

The harness finds any robot that publishes a valid manifest on the same `ROS_DOMAIN_ID`. Your robots do not need to import `rharness`. For an arm that runs MoveIt 2, use the [ready-made connector](moveit.md) instead.

## Try it

This runs the simulated site as ROS nodes and connects the harness to it over DDS only. On Ubuntu 24.04 with ROS 2 Jazzy:

```sh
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
ros2 launch rharness_demo demo.launch.py seed:=41 fleet:=scout=2,drone=1,operator=1
```

In a second terminal, source the same three environments, export the same two DDS variables, and run:

```sh
make web
python -m rharness --backend ros
```

## What a robot provides

| Name | Type | Notes |
| --- | --- | --- |
| `/<id>/s1_manifest` | `std_msgs/String`, transient local | JSON `Manifest`, plus `heartbeat_unix_s`, `status` (`ready` or `busy`) and optional `occupied_zones`. Repeat it: one older than 10 s is ignored |
| `/<id>/execute_skill` | `rharness_interfaces/action/ExecuteSkill` | Returns `success`, `summary`, `data_json` and `image_jpeg`. Must obey cancel |
| `/<id>/joint_states` | `sensor_msgs/JointState` | |
| `/<id>/<camera>/image_raw` | `sensor_msgs/Image`, `rgb8` | One for each camera in the manifest |
| `/tf` | `tf2_msgs/TFMessage` | `world` → `<id>/base_link` |

## What a site can provide

All of these are optional.

| Name | Type | Notes |
| --- | --- | --- |
| `/rharness/site` | `std_msgs/String`, transient local | A JSON [site](extensions.md#a-site) |
| `/rharness/readings` | `std_msgs/String` | JSON list of `{"id", "value", "captured_at"}`. The time is optional |
| `/rharness/sensors/<id>/image_raw` | `sensor_msgs/Image`, `rgb8` | A fixed camera from the site |
| `/rharness/entities` | `std_msgs/String` | JSON list of `Entity` objects |
| `/rharness/environment_changed` | `std_msgs/String` | A message that wakes the agent |

Every DDS participant on the domain is trusted. To restrict discovery, construct `RosBackend(allowed_robots={...}, allowed_hardware={...})`.

## Test

With the environment above:

```sh
python -m pytest -q tests/test_ros_e2e.py
```

Without `rclpy`, this test is skipped and `tests/test_ros.py` covers the bridge with mock messages. The Verify workflow runs both when started by hand.
