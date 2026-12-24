"""ROS middleware integration test, enabled by sourcing the Jazzy overlay."""

import asyncio
import json
import sys

import pytest

from rharness.contracts import Check, Plan, Task
from rharness.fleet import Fleet
from rharness.ros import RosBackend

ROBOTS = {
    "scout_1": {"mast"},
    "scout_2": {"mast"},
    "drone_1": {"down", "gas"},
    "operator_1": {"workspace"},
}


async def _eventually(predicate, timeout_s=15):
    async with asyncio.timeout(timeout_s):
        while not predicate():  # noqa: ASYNC110 - polls ROS and fleet state
            await asyncio.sleep(0.05)


async def test_simulated_site_over_ros(monkeypatch):
    pytest.importorskip("rclpy")
    pytest.importorskip("rharness_interfaces.action")
    pytest.importorskip("rharness_demo.node")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_DOMAIN_ID", "81")
    process = await asyncio.create_subprocess_exec(
        sys.executable,
        "-m",
        "rharness_demo.node",
        "--ros-args",
        "-p",
        "speed:=4.0",
        "-p",
        "seed:=5",
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.STDOUT,
    )
    backend = RosBackend()
    fleet = Fleet(backend)

    def ready():
        assert process.returncode is None, "The ROS simulator exited before discovery"
        return all(
            (robot := fleet.robots.get(name)) is not None
            and robot.online
            and robot.pose
            and set(robot.frames) == cameras
            for name, cameras in ROBOTS.items()
        )

    try:
        await fleet.start()
        # The site, its instruments, robots and cameras all arrive through discovery.
        await _eventually(ready, timeout_s=60)
        await _eventually(
            lambda: (
                "flow_north" in {r.source.id for r in fleet.sensors.readings()}
                and fleet.sensors.read("flow_north").status == "fresh"
                and fleet.sensors.read("cctv").status == "fresh"
                and "V1" in fleet.entities
                # Only the operator has an arm.
                and fleet.robots["operator_1"].joints
            ),
            timeout_s=20,
        )
        assert fleet.describe_site()["documents"]

        rejected = await backend.execute(
            "scout_1", "inspect_bay", {"bay": "nowhere"}, 5.0, lambda *_: None, asyncio.Event()
        )
        assert not rejected.success and "rejected" in rejected.summary

        cancel, feedback = asyncio.Event(), asyncio.Event()
        action = asyncio.create_task(
            backend.execute(
                "scout_2", "inspect_bay", {"bay": "bay_3"}, 60.0, lambda *_: feedback.set(), cancel
            )
        )
        try:
            await asyncio.wait_for(feedback.wait(), timeout=10)
        finally:
            cancel.set()
            stopped = await asyncio.wait_for(action, timeout=10)
        assert not stopped.success and not fleet.quarantine

        plan = Plan(
            goal="Measure one bay",
            tasks=[
                Task(
                    id="inspect",
                    robot="scout_1",
                    skill="inspect_bay",
                    params={"bay": "bay_1"},
                    expect=[Check(sensor="gas_test_1", op=">=", value=0)],
                )
            ],
        )
        run = fleet.dispatch(plan)
        await _eventually(lambda: run.status != "running", timeout_s=90)
        assert run.status == "succeeded", run.view()
        job = run.jobs["inspect"]
        assert job.data and job.image.startswith(b"\xff\xd8") and job.checks[0]["passed"]

        process.terminate()
        await asyncio.wait_for(process.wait(), timeout=15)
        assert process.returncode == 0
        await _eventually(lambda: all(not robot.online for robot in fleet.robots.values()))
    finally:
        await fleet.close()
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
