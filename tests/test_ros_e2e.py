"""ROS middleware integration test, enabled by sourcing the Jazzy overlay."""

import asyncio
import json
import sys

import pytest
from apartment_plan import DEMO

from rharness.fleet import Fleet
from rharness.ros import RosBackend

ROBOT_IDS = ("arm_01", "vacuum_01")
CAMERA_NAME = "camera_3p"


async def _eventually(predicate, timeout_s=15):
    async with asyncio.timeout(timeout_s):
        while not predicate():  # noqa: ASYNC110 - polls ROS and fleet state
            await asyncio.sleep(0.05)


async def test_simulated_clock_publisher_preserves_the_ros_node_clock(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    demo = pytest.importorskip("rharness_demo.node")
    from rclpy.clock import Clock

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", "81")
    rclpy.init()
    try:
        node = demo.DemoNode()
        try:
            assert isinstance(node.get_clock(), Clock)
            node._publish_state()
            assert node.get_clock().now().nanoseconds > 0
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


async def test_ros_demo_contract_and_skills(monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("rharness_interfaces.action")
    pytest.importorskip("rharness_demo.node")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", "81")
    process = await asyncio.create_subprocess_exec(
        sys.executable,
        "-m",
        "rharness_demo.node",
        "--ros-args",
        "-p",
        "speed:=8.0",
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )
    backend = RosBackend()
    fleet = Fleet(backend)
    rclpy.init()
    observer = rclpy.create_node("rharness_test_observer")
    executor = SingleThreadedExecutor()
    executor.add_node(observer)

    try:
        await fleet.start()

        def available():
            assert process.returncode is None, "ROS simulator exited before discovery"
            return all(
                (robot := fleet.robots.get(name)) is not None
                and robot.online
                and robot.pose
                and CAMERA_NAME in robot.frames
                for name in ROBOT_IDS
            )

        await _eventually(available, timeout_s=30)
        assert fleet.snapshot("arm_01", CAMERA_NAME).startswith(b"\xff\xd8")
        assert fleet.robots["arm_01"].joints
        await _eventually(
            lambda: {"cyan_block", "debris_living_room", "debris_desk"} <= set(fleet.entities),
            timeout_s=15,
        )

        observed = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions = [
            (Clock, "/clock", "clock", qos_profile_sensor_data),
            (TFMessage, "/tf_static", "static", latched),
            (JointState, "/arm_01/joint_states", "joints", qos_profile_sensor_data),
            (Image, "/arm_01/camera_3p/image_raw", "image", qos_profile_sensor_data),
            (CameraInfo, "/arm_01/camera_3p/camera_info", "info", qos_profile_sensor_data),
            (String, "/arm_01/s1_manifest", "manifest", latched),
        ]

        def capture(key):
            return lambda message: observed.__setitem__(key, message)

        for message_type, topic, key, qos in subscriptions:
            observer.create_subscription(message_type, topic, capture(key), qos)

        def observed_topics():
            executor.spin_once(timeout_sec=0)
            return len(observed) == len(subscriptions)

        await _eventually(observed_topics)
        manifest = json.loads(observed["manifest"].data)
        assert manifest["id"] == "arm_01"
        assert manifest["status"] == "ready"
        assert manifest["heartbeat_unix_s"] > 0
        assert manifest["skills"][0]["name"] == "sort_blocks"
        clock = observed["clock"].clock
        assert (clock.sec, clock.nanosec) > (0, 0)
        assert observed["joints"].name
        image = observed["image"]
        info = observed["info"]
        assert image.header.frame_id == info.header.frame_id == "arm_01/camera_3p_optical_frame"
        assert info.width == image.width and info.height == image.height and info.k[0] > 0
        assert image.encoding == "rgb8" and len(image.data) == image.step * image.height
        assert {
            (tf.header.frame_id, tf.child_frame_id) for tf in observed["static"].transforms
        } == {("world", f"{robot}/camera_3p_optical_frame") for robot in ROBOT_IDS}

        rejected = await backend.execute(
            "vacuum_01", "vacuum_room", {"room": "unknown"}, 5.0, lambda *_: None, asyncio.Event()
        )
        assert not rejected.success and "rejected" in rejected.summary

        cancel = asyncio.Event()
        feedback = asyncio.Event()
        action = asyncio.create_task(
            backend.execute(
                "vacuum_01",
                "vacuum_room",
                {"room": "living_room"},
                20.0,
                lambda *_: feedback.set(),
                cancel,
            )
        )
        try:
            await asyncio.wait_for(feedback.wait(), timeout=10)
        finally:
            cancel.set()
            cancelled = await asyncio.wait_for(action, timeout=5)
        assert not cancelled.success and "cancelled" in cancelled.summary.lower()
        assert not fleet.quarantine

        run = fleet.dispatch(DEMO)
        await _eventually(lambda: run.status != "running", timeout_s=75)
        assert run.status == "succeeded", run.view()
        assert all(job.image_uri for job in run.jobs.values())

        process.terminate()
        await asyncio.wait_for(process.wait(), timeout=10)
        assert process.returncode == 0
        await _eventually(lambda: all(not robot.online for robot in fleet.robots.values()))
    finally:
        await fleet.close()
        executor.shutdown()
        observer.destroy_node()
        rclpy.try_shutdown()
        if process.returncode is None:
            process.terminate()
        try:
            output, _ = await asyncio.wait_for(process.communicate(), timeout=10)
        except TimeoutError:
            process.kill()
            output, _ = await process.communicate()
        if output:
            print(output.decode(errors="replace"))


async def test_ros_dynamic_discovery_arbitrary_robot_and_entities(monkeypatch):
    import time
    from array import array

    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("rharness_interfaces.action")
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    from rharness.ros import ENTITIES_TOPIC

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", "81")
    robot_id = "custom_bot_9"
    camera = "wrist_cam"
    rclpy.init()
    pub_node = rclpy.create_node("rharness_custom_bot_pub")
    executor = SingleThreadedExecutor()
    executor.add_node(pub_node)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    manifest_pub = pub_node.create_publisher(String, f"/{robot_id}/s1_manifest", latched)
    image_pub = pub_node.create_publisher(
        Image, f"/{robot_id}/{camera}/image_raw", qos_profile_sensor_data
    )
    tf_pub = pub_node.create_publisher(TFMessage, "/tf", 10)
    entities_pub = pub_node.create_publisher(String, ENTITIES_TOPIC, 10)

    def publish_all():
        payload = {
            "id": robot_id,
            "policy": "external_ur",
            "mode": "autonomous",
            "hardware": "UR5e",
            "cameras": [camera],
            "skills": [
                {
                    "name": "pick",
                    "description": "Pick an item.",
                    "params_schema": {
                        "type": "object",
                        "properties": {},
                        "additionalProperties": False,
                    },
                    "zones": ["cell_x"],
                }
            ],
            "heartbeat_unix_s": time.time(),
            "status": "ready",
            "occupied_zones": ["cell_x"],
        }
        manifest_pub.publish(String(data=json.dumps(payload)))
        image = Image(
            height=2,
            width=2,
            encoding="rgb8",
            step=6,
            data=array("B", [20, 180, 240] * 4),
        )
        image_pub.publish(image)
        tf = TransformStamped()
        tf.header.frame_id = "world"
        tf.child_frame_id = f"{robot_id}/base_link"
        tf.transform.translation.x = 1.5
        tf.transform.translation.y = -0.5
        tf.transform.rotation.w = 1.0
        tf_pub.publish(TFMessage(transforms=[tf]))
        entities = [
            {
                "id": "crate_1",
                "kind": "crate",
                "label": "Inbound crate",
                "zone": "cell_x",
                "pose": [1.5, -0.5, 0.0],
                "held_by": None,
                "attributes": {"ready": True},
            }
        ]
        entities_pub.publish(String(data=json.dumps(entities)))

    timer = pub_node.create_timer(0.1, publish_all)
    publish_all()
    backend = RosBackend(discovery_period_s=0.1)
    fleet = Fleet(backend)
    try:
        await fleet.start()

        def discovered():
            executor.spin_once(timeout_sec=0)
            robot = fleet.robots.get(robot_id)
            return (
                robot is not None
                and robot.online
                and robot.manifest.hardware == "UR5e"
                and robot.occupied_zones == frozenset({"cell_x"})
                and bool(robot.pose)
                and camera in robot.frames
                and "crate_1" in fleet.entities
            )

        await _eventually(discovered, timeout_s=20)
        robot = fleet.robots[robot_id]
        assert robot.pose == pytest.approx([1.5, -0.5, 0.0])
        assert fleet.snapshot(robot_id, camera).startswith(b"\xff\xd8")
        assert fleet.entities["crate_1"].kind == "crate"
    finally:
        await fleet.close()
        pub_node.destroy_timer(timer)
        executor.shutdown()
        pub_node.destroy_node()
        rclpy.try_shutdown()
