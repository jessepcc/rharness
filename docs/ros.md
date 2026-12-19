# ROS 2 Jazzy

`RosBackend` discovers any robot publishing a valid, fresh `/<id>/s1_manifest` topic (any valid `Name` ID, any `hardware` string, any declared `cameras`).

## Build and run the demo

On Ubuntu 24.04 with ROS 2 Jazzy and Python 3.12:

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
ros2 launch rharness_demo demo.launch.py
```

In a second terminal with the same DDS environment:

```sh
source /opt/ros/jazzy/setup.bash
source .venv/bin/activate
source ros2/install/setup.bash
export ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
make web
python -m rharness --backend ros
```

## Transport contract

| Topic / Action | Interface | Notes |
| --- | --- | --- |
| `/<id>/s1_manifest` | `std_msgs/msg/String` (transient-local) | JSON `Manifest` + `heartbeat_unix_s`, `status` (`ready` \| `busy`), optional `occupied_zones`. `data.id` must match `<id>`. |
| `/<id>/execute_skill` | `rharness_interfaces/action/ExecuteSkill` | `skill_name`, `params_json`, `timeout_s` → `progress`, `status` → `success`, `summary`, `image_uri`. |
| `/<id>/joint_states` | `sensor_msgs/msg/JointState` | Sensor-data QoS. |
| `/<id>/<camera>/image_raw` | `sensor_msgs/msg/Image` (`rgb8`) | Subscribed dynamically for every camera in `manifest.cameras`. |
| `/tf` | `tf2_msgs/msg/TFMessage` | `world` → `<id>/base_link`. |
| `/rharness/environment_changed` | `std_msgs/msg/String` | Emits wake-worthy scene change events. |
| `/rharness/entities` | `std_msgs/msg/String` | Optional JSON array of `Entity` objects merged into shared world state. |

Keep traffic on a local DDS domain. Optional filters: `RosBackend(allowed_robots={...}, allowed_hardware={...})`.

## Integration test

```sh
ROS_DOMAIN_ID=81 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python -m pytest -q tests/test_ros_e2e.py
```
