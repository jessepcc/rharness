"""Run the simulated site behind plain ROS topics and actions, as a real fleet would appear.

The simulator normally reports to a ``Fleet`` in the same process. Here this node takes the
fleet's place and forwards every report to ROS, so ``rharness --backend ros`` can run elsewhere.
"""

from __future__ import annotations

import asyncio
import io
import json
import math
import signal
import threading
import time
from array import array
from concurrent.futures import TimeoutError as FutureTimeout
from functools import partial
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import TransformStamped
from PIL import Image as PillowImage
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rharness_interfaces.action import ExecuteSkill
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from rharness.contracts import Manifest, Result
from rharness.ros import ENTITIES_TOPIC, ENVIRONMENT_TOPIC, READINGS_TOPIC, SITE_TOPIC
from rharness.sim.backend import SimBackend, parse_roster

ENTITY_PERIOD_S = 0.5
FRAME_GAP_S = 0.15


class DemoNode(Node):
    """Publishers and action servers around one simulated site."""

    # The simulator reads these two fields from its fleet.
    tool_calls = 0
    resetting = False

    def __init__(self):
        super().__init__("rharness_virtual_site")
        seed = self.declare_parameter("seed", -1).value
        roster = self.declare_parameter("fleet", "").value
        self._sim = SimBackend(
            speed=self.declare_parameter("speed", 1.0).value,
            seed=seed if seed >= 0 else None,
            roster=parse_roster(roster) if roster else None,
        )
        self.sensors = SimpleNamespace(put=self._put, put_frame=self._put_frame)
        self._loop = asyncio.get_running_loop()
        self._frames_task: asyncio.Task | None = None
        self._lock = threading.Lock()
        self._manifests: dict[str, Manifest] = {}
        self._occupied: dict[str, list[str]] = {}
        self._busy: set[str] = set()
        self._cancels: set[asyncio.Event] = set()
        self._stopping = False
        self._readings: dict[str, dict] = {}
        self._entities: tuple[float, str] = (0.0, "")
        self._image_pubs: dict[str, object] = {}
        self._latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._site_pub = self.create_publisher(String, SITE_TOPIC, self._latched)
        self._environment_pub = self.create_publisher(String, ENVIRONMENT_TOPIC, 10)
        self._entities_pub = self.create_publisher(String, ENTITIES_TOPIC, 10)
        self._readings_pub = self.create_publisher(String, READINGS_TOPIC, 10)
        self._tf = TransformBroadcaster(self)
        self._manifest_pubs = {}
        self._joint_pubs = {}
        self._servers = []
        group = ReentrantCallbackGroup()
        for robot in self._sim.roster:
            self._manifest_pubs[robot] = self.create_publisher(
                String, f"/{robot}/s1_manifest", self._latched
            )
            self._joint_pubs[robot] = self.create_publisher(
                JointState, f"/{robot}/joint_states", qos_profile_sensor_data
            )
            self._servers.append(
                ActionServer(
                    self,
                    ExecuteSkill,
                    f"/{robot}/execute_skill",
                    execute_callback=partial(self._execute, robot),
                    goal_callback=partial(self._admit, robot),
                    cancel_callback=lambda _: CancelResponse.ACCEPT,
                    callback_group=group,
                )
            )

    async def start(self):
        await self._sim.start(self)
        self._frames_task = asyncio.create_task(self._stream_cameras())

    # Reports from the simulator, all on the asyncio thread

    def install(self, site, *, namespace="default"):
        self._site_pub.publish(String(data=site.model_dump_json()))

    def register(self, manifest: Manifest):
        with self._lock:
            self._manifests[manifest.id] = manifest
            busy = manifest.id in self._busy
        data = manifest.model_dump(mode="json") | {
            "heartbeat_unix_s": time.time(),
            "status": "busy" if busy else "ready",
            "occupied_zones": self._occupied.get(manifest.id, []),
        }
        self._manifest_pubs[manifest.id].publish(String(data=json.dumps(data)))

    def observe(self, robot, *, pose=None, joints=None, occupied_zones=None):
        stamp = self.get_clock().now().to_msg()
        if occupied_zones is not None:
            self._occupied[robot] = sorted(occupied_zones)
        if pose is not None:
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = "world"
            transform.child_frame_id = f"{robot}/base_link"
            transform.transform.translation.x = float(pose[0])
            transform.transform.translation.y = float(pose[1])
            transform.transform.rotation.z = math.sin(pose[2] / 2)
            transform.transform.rotation.w = math.cos(pose[2] / 2)
            self._tf.sendTransform(transform)
        if joints:
            message = JointState(
                name=list(joints), position=[float(value) for value in joints.values()]
            )
            message.header.stamp = stamp
            self._joint_pubs[robot].publish(message)

    def set_entities(self, entities, *, namespace="default", baseline=False):
        # ROS carries whole states, not changes, so a baseline is published like any other.
        # The simulator reports readings before entities. Keep that order on the wire.
        if self._readings:
            self._readings_pub.publish(String(data=json.dumps(list(self._readings.values()))))
            self._readings.clear()
        text = json.dumps([entity.model_dump(mode="json") for entity in entities])
        now = time.monotonic()
        if text != self._entities[1] or now - self._entities[0] >= ENTITY_PERIOD_S:
            self._entities = (now, text)
            self._entities_pub.publish(String(data=text))

    def change(self, message):
        self._environment_pub.publish(String(data=message))

    def _put(self, sensor, value, captured_at=None):
        self._readings[sensor] = {
            "id": sensor,
            "value": float(value),
            "captured_at": captured_at or time.time(),
        }

    def _put_frame(self, sensor, jpeg, captured_at=None):
        self._publish_image(f"/rharness/sensors/{sensor}/image_raw", jpeg)

    def _publish_image(self, topic, jpeg):
        if topic not in self._image_pubs:
            self._image_pubs[topic] = self.create_publisher(Image, topic, qos_profile_sensor_data)
        with PillowImage.open(io.BytesIO(jpeg)) as frame:
            rgb = frame.convert("RGB")
        width, height = rgb.size
        image = Image(
            height=height,
            width=width,
            encoding="rgb8",
            step=width * 3,
            data=array("B", rgb.tobytes()),
        )
        image.header.stamp = self.get_clock().now().to_msg()
        self._image_pubs[topic].publish(image)

    async def _stream_cameras(self):
        while True:
            for robot, manifest in list(self._manifests.items()):
                for camera in manifest.cameras:
                    jpeg = await self._sim.capture(robot, camera)
                    self._publish_image(f"/{robot}/{camera}/image_raw", jpeg)
                    await asyncio.sleep(FRAME_GAP_S)
            await asyncio.sleep(FRAME_GAP_S)

    # Goals, on the ROS executor's threads

    def _admit(self, robot, goal):
        try:
            params = json.loads(goal.params_json)
            with self._lock:
                manifest = self._manifests[robot]
                free = robot not in self._busy and not self._stopping
            manifest.skill(goal.skill_name).resolve(params)
        except (KeyError, TypeError, ValueError, RecursionError):
            return GoalResponse.REJECT
        ok = free and 0 < goal.timeout_s <= 3600
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    async def _run_skill(self, robot, goal, feedback, cancel):
        self._cancels.add(cancel)
        timed_out = False

        def expire():
            nonlocal timed_out
            timed_out = not cancel.is_set()
            cancel.set()

        timer = self._loop.call_later(goal.timeout_s, expire)
        try:
            result = await self._sim.execute(
                robot,
                goal.skill_name,
                json.loads(goal.params_json),
                goal.timeout_s,
                feedback,
                cancel,
            )
        finally:
            timer.cancel()
            self._cancels.discard(cancel)
        if timed_out and not result.success:
            return Result(success=False, summary="Simulated skill timed out")
        return result

    def _execute(self, robot, handle):
        with self._lock:
            taken = robot in self._busy or self._stopping
            if not taken:
                self._busy.add(robot)
        if taken:
            handle.abort()
            return ExecuteSkill.Result(success=False, summary="Robot is busy")
        cancel = asyncio.Event()

        def feedback(progress, status):
            handle.publish_feedback(ExecuteSkill.Feedback(progress=float(progress), status=status))

        try:
            pending = asyncio.run_coroutine_threadsafe(
                self._run_skill(robot, handle.request, feedback, cancel), self._loop
            )
            while True:
                if handle.is_cancel_requested:
                    self._loop.call_soon_threadsafe(cancel.set)
                try:
                    result = pending.result(timeout=0.025)
                    break
                except FutureTimeout:
                    if pending.done():
                        raise
            if result.success:
                handle.succeed()
            elif handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
            return ExecuteSkill.Result(
                success=result.success,
                summary=result.summary,
                data_json=json.dumps(result.data),
                image_jpeg=array("B", result.image or b""),
            )
        except Exception as error:
            self.get_logger().error(f"{robot} simulated skill failed: {error}")
            if handle.is_active:
                handle.abort()
            return ExecuteSkill.Result(success=False, summary="Simulation failed")
        finally:
            with self._lock:
                self._busy.discard(robot)

    async def stop(self):
        with self._lock:
            self._stopping = True
        while True:
            for cancel in list(self._cancels):
                cancel.set()
            with self._lock:
                if not self._busy:
                    break
            await asyncio.sleep(0.025)
        if self._frames_task is not None:
            self._frames_task.cancel()
            await asyncio.gather(self._frames_task, return_exceptions=True)
            await self._sim.close()

    def destroy_node(self):
        for server in self._servers:
            server.destroy()
        return super().destroy_node()


async def _main(args):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    loop = asyncio.get_running_loop()
    shutdown = asyncio.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(signum, shutdown.set)
    node = DemoNode()
    # Each running skill holds one thread, so leave some for everything else.
    executor = MultiThreadedExecutor(num_threads=12)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        finally:
            loop.call_soon_threadsafe(shutdown.set)

    thread = threading.Thread(target=spin, name="rharness-demo-ros")
    try:
        await node.start()
        thread.start()
        await shutdown.wait()
    finally:
        await node.stop()
        await asyncio.to_thread(executor.shutdown)
        if thread.ident is not None:
            await asyncio.to_thread(thread.join)
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    asyncio.run(_main(args))


if __name__ == "__main__":
    main()
