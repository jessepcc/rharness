"""Optional ROS 2 transport for the virtual S1 fleet."""

import asyncio
import io
import json
import math
import threading
import time
from collections.abc import Callable
from functools import partial
from typing import TYPE_CHECKING

from .contracts import Manifest, Result, StopUnconfirmed

if TYPE_CHECKING:
    from .fleet import Fleet


ROBOT_IDS = ("arm_01", "vacuum_01")
CAMERA_NAME = "camera_3p"
ENVIRONMENT_TOPIC = "/rharness/environment_changed"

_CANCEL_GRACE_S = 3.0
_MANIFEST_MAX_AGE_S = 10.0


class _CancellationRequested(Exception):
    pass


def _as_async_future(ros_future):
    loop = asyncio.get_running_loop()
    future = loop.create_future()

    def resolve(done):
        if future.done():
            return
        try:
            future.set_result(done.result())
        except Exception as error:
            future.set_exception(error)

    def schedule(done):
        if not loop.is_closed():
            loop.call_soon_threadsafe(resolve, done)

    ros_future.add_done_callback(schedule)
    return future


async def _wait_for_ros(future, cancellation, deadline):
    timeout = max(0, deadline - asyncio.get_running_loop().time())
    done, _ = await asyncio.wait(
        (future, cancellation), timeout=timeout, return_when=asyncio.FIRST_COMPLETED
    )
    if future in done:
        return future.result()
    if cancellation in done:
        raise _CancellationRequested
    raise TimeoutError


class RosBackend:
    """Bridge ROS callbacks to the asyncio thread that owns the fleet."""

    def __init__(self):
        self._loop = None
        self._node = None
        self._executor = None
        self._thread = None
        self._clients = {}
        self._heard_at = {}

    async def start(self, fleet: "Fleet"):
        if self._node is not None:
            raise RuntimeError("The ROS backend is already running")
        try:
            import rclpy
            from action_msgs.msg import GoalStatus
            from rclpy.action import ActionClient
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
            from rharness_interfaces.action import ExecuteSkill
            from sensor_msgs.msg import Image, JointState
            from std_msgs.msg import String
            from tf2_msgs.msg import TFMessage
        except ImportError as error:
            raise RuntimeError(
                "ROS backend requires ROS 2 Jazzy and the built rharness_interfaces overlay. "
                "See docs/ros.md."
            ) from error

        self._fleet = fleet
        self._loop = asyncio.get_running_loop()
        self._action = ExecuteSkill
        self._goal_status = GoalStatus
        self._context = Context()
        rclpy.init(context=self._context)
        try:
            self._node = Node("rharness_client", context=self._context)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            manifest_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            for robot in ROBOT_IDS:
                self._clients[robot] = ActionClient(
                    self._node, ExecuteSkill, f"/{robot}/execute_skill"
                )
                self._node.create_subscription(
                    String, f"/{robot}/s1_manifest", partial(self._on_manifest, robot), manifest_qos
                )
                self._node.create_subscription(
                    JointState,
                    f"/{robot}/joint_states",
                    partial(self._on_joints, robot),
                    qos_profile_sensor_data,
                )
                self._node.create_subscription(
                    Image,
                    f"/{robot}/{CAMERA_NAME}/image_raw",
                    partial(self._on_image, robot),
                    qos_profile_sensor_data,
                )
            self._node.create_subscription(TFMessage, "/tf", self._on_tf, 10)
            self._node.create_subscription(
                String,
                ENVIRONMENT_TOPIC,
                lambda message: self._deliver(fleet.change, message.data),
                10,
            )
            self._thread = threading.Thread(
                target=self._executor.spin, name="rharness-ros", daemon=True
            )
            self._thread.start()
        except BaseException:
            await self.close()
            raise

    async def close(self):
        self._loop = None
        if self._executor is not None:
            await asyncio.to_thread(self._executor.shutdown)
            self._executor = None
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join)
            self._thread = None
        if self._node is not None:
            for client in self._clients.values():
                client.destroy()
            self._clients.clear()
            self._node.destroy_node()
            self._node = None
        if getattr(self, "_context", None) is not None:
            self._context.try_shutdown()
            self._context = None
        self._heard_at.clear()

    def _deliver(self, callback, *args, **kwargs):
        loop = self._loop
        if loop is not None:
            loop.call_soon_threadsafe(partial(callback, *args, **kwargs))

    def _on_manifest(self, robot, message):
        if len(message.data) > 65536:
            return
        try:
            data = json.loads(message.data)
            if (
                not isinstance(data, dict)
                or data.get("id") != robot
                or data.get("hardware") != "MuJoCo"
            ):
                return
            stamp = data.pop("heartbeat_unix_s", None)
            status = data.pop("status", None)
            if status not in ("ready", "busy") or type(stamp) not in (int, float):
                return
            if not math.isfinite(stamp) or abs(time.time() - stamp) > _MANIFEST_MAX_AGE_S:
                return
            manifest = Manifest.model_validate(data)
        except (ValueError, OverflowError, RecursionError):
            return
        self._deliver(self._register, manifest)

    def _register(self, manifest):
        self._heard_at[manifest.id] = asyncio.get_running_loop().time()
        self._fleet.register(manifest)

    def _on_joints(self, robot, message):
        if len(message.name) != len(message.position):
            return
        if not all(math.isfinite(position) for position in message.position):
            return
        joints = dict(zip(message.name, message.position, strict=True))
        self._deliver(self._fleet.observe, robot, joints=joints)

    def _on_tf(self, message):
        base_frames = {f"{robot}/base_link": robot for robot in ROBOT_IDS}
        for transform in message.transforms:
            if transform.header.frame_id != "world":
                continue
            robot = base_frames.get(transform.child_frame_id)
            if robot is None:
                continue
            position = transform.transform.translation
            orientation = transform.transform.rotation
            yaw = math.atan2(
                2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1 - 2 * (orientation.y**2 + orientation.z**2),
            )
            pose = [position.x, position.y, yaw]
            if all(math.isfinite(value) for value in pose):
                self._deliver(self._fleet.observe, robot, pose=pose)

    def _on_image(self, robot, message):
        from PIL import Image

        width, height = message.width, message.height
        if message.encoding != "rgb8" or not 0 < width <= 4096 or not 0 < height <= 4096:
            return
        if message.step < width * 3 or len(message.data) != message.step * height:
            return
        try:
            image = Image.frombytes(
                "RGB", (width, height), bytes(message.data), "raw", "RGB", message.step, 1
            )
            with io.BytesIO() as output:
                image.save(output, format="JPEG", quality=85)
                self._deliver(self._fleet.frame, robot, CAMERA_NAME, output.getvalue())
        except (ValueError, OSError):
            return

    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback: Callable[[float, str], None],
        cancel: asyncio.Event,
    ) -> Result:
        client = self._clients.get(robot)
        loop = asyncio.get_running_loop()
        last_heard = self._heard_at.get(robot)
        if client is None or last_heard is None or loop.time() - last_heard > _MANIFEST_MAX_AGE_S:
            return Result(success=False, summary=f"ROS simulation is unavailable for {robot}")
        deadline = loop.time() + timeout_s
        while not client.server_is_ready():
            remaining = deadline - loop.time()
            if remaining <= 0:
                return Result(success=False, summary=f"ROS action server unavailable for {robot}")
            try:
                await asyncio.wait_for(cancel.wait(), min(0.1, remaining))
            except TimeoutError:
                continue
            return Result(success=False, summary="Cancelled before the ROS goal was sent")
        if cancel.is_set():
            return Result(success=False, summary="Cancelled before the ROS goal was sent")
        request = self._action.Goal(
            skill_name=skill,
            params_json=json.dumps(params, allow_nan=False),
            timeout_s=max(0.001, deadline - loop.time()),
        )

        def on_feedback(message):
            progress = message.feedback.progress
            if math.isfinite(progress):
                self._deliver(feedback, min(1.0, max(0.0, progress)), message.feedback.status)

        cancellation = asyncio.create_task(cancel.wait())
        result_future = None
        try:
            try:
                goal_future = _as_async_future(
                    client.send_goal_async(request, feedback_callback=on_feedback)
                )
            except Exception as error:
                raise StopUnconfirmed(
                    f"Could not establish delivery of the ROS goal for {robot}"
                ) from error
            try:
                goal = await _wait_for_ros(goal_future, cancellation, deadline)
                if not goal.accepted:
                    return Result(success=False, summary="ROS action server rejected the goal")
                result_future = _as_async_future(goal.get_result_async())
                response = await _wait_for_ros(result_future, cancellation, deadline)
                return self._terminal(response)
            except _CancellationRequested:
                return await self._stop(robot, goal_future, result_future)
            except TimeoutError:
                result = await self._stop(robot, goal_future, result_future)
                return Result(success=False, summary=f"ROS skill timed out. {result.summary}")
            except asyncio.CancelledError:
                await self._stop(robot, goal_future, result_future)
                raise
            except StopUnconfirmed:
                raise
            except Exception:
                return await self._stop(robot, goal_future, result_future)
        finally:
            cancellation.cancel()

    def _terminal(self, response):
        status = self._goal_status
        if response.status not in (
            status.STATUS_SUCCEEDED,
            status.STATUS_ABORTED,
            status.STATUS_CANCELED,
        ):
            raise StopUnconfirmed(f"ROS action returned nonterminal status {response.status}")
        return Result(
            success=response.status == status.STATUS_SUCCEEDED and response.result.success,
            summary=response.result.summary,
            image_uri=response.result.image_uri or None,
        )

    async def _stop(self, robot, goal_future, result_future):
        try:
            async with asyncio.timeout(_CANCEL_GRACE_S):
                goal = await asyncio.shield(goal_future)
                if not goal.accepted:
                    return Result(success=False, summary="ROS action server rejected the goal")
                if result_future is None:
                    result_future = _as_async_future(goal.get_result_async())
                if not result_future.done():
                    try:
                        goal.cancel_goal_async()
                    except Exception:
                        pass  # A goal finishing concurrently may still have a terminal result.
                return self._terminal(await asyncio.shield(result_future))
        except Exception as error:
            raise StopUnconfirmed(f"ROS action could not confirm a stop for {robot}") from error

    def install_routes(self, app, fleet: "Fleet", controls) -> None:
        from .apartment import DEMO

        @app.post("/api/demo")
        async def demo():
            if controls.locked() or any(r.status == "running" for r in fleet.runs.values()):
                raise ValueError("Finish the current mission first")
            async with controls:
                return fleet.dispatch(DEMO).view()
