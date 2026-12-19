"""Publish the shared MuJoCo scene and expose its simulated policies as actions."""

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

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from PIL import Image as PillowImage
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rharness_interfaces.action import ExecuteSkill
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rharness.contracts import Entity, Manifest, Result
from rharness.ros import ENTITIES_TOPIC, ENVIRONMENT_TOPIC
from rharness.sim import SimBackend

DEMO_ROBOTS = ("arm_01", "vacuum_01")
DEMO_CAMERA = "camera_3p"


class DemoNode(Node):
    """ROS publishers and goal admission around one virtual simulation."""

    def __init__(self):
        super().__init__("rharness_virtual_scene")
        self._sim = SimBackend(speed=self.declare_parameter("speed", 1.0).value)
        self._sim_started = False
        self._loop = asyncio.get_running_loop()
        self._started_ns = time.monotonic_ns()
        self._stamp = Time()
        self._lock = threading.Lock()
        self._manifests: dict[str, Manifest] = {}
        self._reservations: dict[str, tuple[str, ...]] = {}
        self._active_cancels: set[asyncio.Event] = set()
        self._stopping = False
        self._poses = {}
        self._joints = {}
        self._occupied_zones: dict[str, list[str]] = {}
        self._manifest_pubs = {}
        self._joint_pubs = {}
        self._image_pubs = {}
        self._info_pubs = {}
        self._camera_fov = {}
        self._servers = []
        # rclpy.Node owns _clock and supplies it to timers and action servers.
        self._clock_pub = self.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self._environment = self.create_publisher(String, ENVIRONMENT_TOPIC, 10)
        self._entities_pub = self.create_publisher(String, ENTITIES_TOPIC, 10)
        self._tf = TransformBroadcaster(self)
        self._tf_static = StaticTransformBroadcaster(self)
        manifest_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._action_group = ReentrantCallbackGroup()
        for robot in DEMO_ROBOTS:
            self._manifest_pubs[robot] = self.create_publisher(
                String, f"/{robot}/s1_manifest", manifest_qos
            )
            self._joint_pubs[robot] = self.create_publisher(
                JointState, f"/{robot}/joint_states", qos_profile_sensor_data
            )
            self._image_pubs[robot] = self.create_publisher(
                Image, f"/{robot}/{DEMO_CAMERA}/image_raw", qos_profile_sensor_data
            )
            self._info_pubs[robot] = self.create_publisher(
                CameraInfo, f"/{robot}/{DEMO_CAMERA}/camera_info", qos_profile_sensor_data
            )
            self._servers.append(
                ActionServer(
                    self,
                    ExecuteSkill,
                    f"/{robot}/execute_skill",
                    execute_callback=partial(self._execute, robot),
                    goal_callback=partial(self._admit, robot),
                    cancel_callback=lambda _: CancelResponse.ACCEPT,
                    callback_group=self._action_group,
                )
            )
        self.create_timer(0.05, self._publish_state)

    async def start(self):
        await self._sim.start(self)
        self._sim_started = True
        transforms = []
        for robot in DEMO_ROBOTS:
            position, orientation, fov = await self._sim.camera_calibration(robot)
            self._camera_fov[robot] = fov
            transform = TransformStamped()
            transform.header.frame_id = "world"
            transform.header.stamp = self._stamp
            transform.child_frame_id = f"{robot}/{DEMO_CAMERA}_optical_frame"
            translation = transform.transform.translation
            translation.x, translation.y, translation.z = position
            rotation = transform.transform.rotation
            rotation.x, rotation.y, rotation.z, rotation.w = orientation
            transforms.append(transform)
        self._tf_static.sendTransform(transforms)

    def register(self, manifest: Manifest):
        with self._lock:
            self._manifests[manifest.id] = manifest
        self._publish_manifest(manifest.id)

    def observe(self, robot, *, pose=None, joints=None, occupied_zones=None):
        with self._lock:
            if pose is not None:
                self._poses[robot] = tuple(pose)
            if joints is not None:
                self._joints[robot] = dict(joints)
            if occupied_zones is not None:
                self._occupied_zones[robot] = sorted(occupied_zones)

    def set_entities(self, entities: list[Entity], *, namespace: str = "default"):
        del namespace
        payload = [Entity.model_validate(e.model_dump()).model_dump(mode="json") for e in entities]
        self._entities_pub.publish(String(data=json.dumps(payload)))

    def frame(self, robot, camera, jpeg):
        if robot not in self._camera_fov or camera != DEMO_CAMERA:
            return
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
        image.header.stamp = self._stamp
        image.header.frame_id = f"{robot}/{DEMO_CAMERA}_optical_frame"
        fov = self._camera_fov[robot]
        focal = height / (2 * math.tan(math.radians(fov) / 2))
        cx, cy = (width - 1) / 2, (height - 1) / 2
        info = CameraInfo(
            header=image.header,
            height=height,
            width=width,
            distortion_model="plumb_bob",
            d=[0.0] * 5,
            k=[focal, 0.0, cx, 0.0, focal, cy, 0.0, 0.0, 1.0],
            r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            p=[focal, 0.0, cx, 0.0, 0.0, focal, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
        )
        self._image_pubs[robot].publish(image)
        self._info_pubs[robot].publish(info)

    def change(self, message):
        self._environment.publish(String(data=message))

    def _publish_manifest(self, robot):
        with self._lock:
            manifest = self._manifests.get(robot)
            active = robot in self._reservations
            occupied = list(self._occupied_zones.get(robot, ()))
        if manifest is not None:
            data = manifest.model_dump(mode="json")
            data.update(
                heartbeat_unix_s=time.time(),
                status="busy" if active else "ready",
                occupied_zones=occupied,
            )
            self._manifest_pubs[robot].publish(String(data=json.dumps(data)))

    def _publish_state(self):
        elapsed = time.monotonic_ns() - self._started_ns
        seconds, nanoseconds = divmod(elapsed, 1_000_000_000)
        self._stamp = Time(sec=seconds, nanosec=nanoseconds)
        self._clock_pub.publish(Clock(clock=self._stamp))
        transforms = []
        with self._lock:
            poses = self._poses.copy()
            joint_states = self._joints.copy()
        for robot, (x, y, yaw) in poses.items():
            transform = TransformStamped()
            transform.header.stamp = self._stamp
            transform.header.frame_id = "world"
            transform.child_frame_id = f"{robot}/base_link"
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = math.sin(yaw / 2)
            transform.transform.rotation.w = math.cos(yaw / 2)
            transforms.append(transform)
        if transforms:
            self._tf.sendTransform(transforms)
        for robot, positions in joint_states.items():
            joints = JointState(name=list(positions), position=list(positions.values()))
            joints.header.stamp = self._stamp
            self._joint_pubs[robot].publish(joints)

    def _admit(self, robot, goal):
        if self._available(robot, goal, reserve=False):
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def _available(self, robot, goal, *, reserve):
        if not 0 < goal.timeout_s <= 3600 or len(goal.params_json) > 65536:
            return False
        try:
            params = json.loads(goal.params_json)
            with self._lock:
                manifest = self._manifests.get(robot)
            if manifest is None or manifest.mode != "autonomous":
                return False
            zones = manifest.skill(goal.skill_name).resolve(params)
        except (ValueError, RecursionError):
            return False
        with self._lock:
            active_zones = {zone for reserved in self._reservations.values() for zone in reserved}
            if self._stopping or robot in self._reservations or active_zones.intersection(zones):
                return False
            if reserve:
                self._reservations[robot] = zones
        return True

    async def _run_skill(self, robot, goal, feedback, cancel):
        self._active_cancels.add(cancel)
        if self._stopping:
            cancel.set()
        timed_out = False

        def expire():
            nonlocal timed_out
            if not cancel.is_set():
                timed_out = True
                cancel.set()

        timeout = self._loop.call_later(goal.timeout_s, expire)
        try:
            if cancel.is_set():
                return Result(success=False, summary="Cancelled before simulation started"), False
            result = await self._sim.execute(
                robot,
                goal.skill_name,
                json.loads(goal.params_json),
                goal.timeout_s,
                feedback,
                cancel,
            )
            return result, timed_out
        finally:
            timeout.cancel()
            self._active_cancels.remove(cancel)

    def _execute(self, robot, handle):
        # Reserve only after ROS accepts the handle. A failed goal response cannot strand a zone.
        if not self._available(robot, handle.request, reserve=True):
            if handle.is_cancel_requested:
                handle.canceled()
                return ExecuteSkill.Result(success=False, summary="Simulated skill cancelled")
            handle.abort()
            return ExecuteSkill.Result(success=False, summary="Robot or required zone unavailable")
        cancel = asyncio.Event()
        if handle.is_cancel_requested:
            self._loop.call_soon_threadsafe(cancel.set)

        def feedback(progress, status):
            if not cancel.is_set():
                handle.publish_feedback(ExecuteSkill.Feedback(progress=progress, status=status))

        try:
            pending = asyncio.run_coroutine_threadsafe(
                self._run_skill(robot, handle.request, feedback, cancel), self._loop
            )
            while not pending.done():
                if handle.is_cancel_requested:
                    self._loop.call_soon_threadsafe(cancel.set)
                try:
                    pending.result(timeout=0.025)
                except FutureTimeout:
                    continue
            result, timed_out = pending.result()
            if handle.is_cancel_requested:
                handle.canceled()
                return ExecuteSkill.Result(success=False, summary="Simulated skill cancelled")
            if timed_out:
                handle.abort()
                return ExecuteSkill.Result(success=False, summary="Simulated skill timed out")
            if result.success:
                handle.succeed()
            else:
                handle.abort()
            return ExecuteSkill.Result(
                success=result.success,
                summary=result.summary,
                image_uri=result.image_uri or "",
            )
        except Exception as error:
            self.get_logger().error(f"{robot} simulated skill failed: {error}")
            if handle.is_active:
                if handle.is_cancel_requested:
                    handle.canceled()
                else:
                    handle.abort()
            return ExecuteSkill.Result(success=False, summary="Simulation failed")
        finally:
            with self._lock:
                self._reservations.pop(robot, None)

    async def stop(self):
        with self._lock:
            self._stopping = True
        for cancel in self._active_cancels:
            cancel.set()
        while True:
            with self._lock:
                if not self._reservations:
                    break
            await asyncio.sleep(0.025)
        if self._sim_started:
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
    executor = MultiThreadedExecutor(num_threads=4)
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
