"""Optional ROS 2 transport: discovers robots, cameras, site sensors and entities on the graph."""

from __future__ import annotations

import asyncio
import io
import json
import logging
import math
import re
import threading
import time
from collections.abc import Callable
from functools import partial
from typing import TYPE_CHECKING

from .contracts import Entity, Manifest, Result, StopUnconfirmed
from .site import Site

if TYPE_CHECKING:
    from .fleet import Fleet


ENVIRONMENT_TOPIC = "/rharness/environment_changed"
ENTITIES_TOPIC = "/rharness/entities"
SITE_TOPIC = "/rharness/site"
READINGS_TOPIC = "/rharness/readings"

_MANIFEST_TOPIC_RE = re.compile(r"^/([a-zA-Z][a-zA-Z0-9_]{0,62})/s1_manifest$")
_CANCEL_GRACE_S = 3.0
_MANIFEST_MAX_AGE_S = 10.0
_MAX_PAYLOAD_BYTES = 65536
_MAX_SITE_BYTES = 1024 * 1024

_log = logging.getLogger(__name__)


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


def _to_jpeg(message) -> bytes | None:
    """Encode a well-formed ``rgb8`` image message, or return None."""
    from PIL import Image

    width, height = message.width, message.height
    if message.encoding != "rgb8" or not 0 < width <= 4096 or not 0 < height <= 4096:
        return None
    if message.step < width * 3 or len(message.data) != message.step * height:
        return None
    try:
        image = Image.frombytes(
            "RGB", (width, height), bytes(message.data), "raw", "RGB", message.step, 1
        )
        with io.BytesIO() as output:
            image.save(output, format="JPEG", quality=85)
            return output.getvalue()
    except (ValueError, OSError):
        return None


def _to_data(text: str) -> dict:
    """Measurements are optional evidence, so a malformed payload is dropped, not trusted."""
    if not text or len(text) > _MAX_PAYLOAD_BYTES:
        return {}
    try:
        data = json.loads(text)
        json.dumps(data, allow_nan=False)
    except (ValueError, RecursionError):
        return {}
    return data if isinstance(data, dict) else {}


class RosBackend:
    """Bridge ROS callbacks to the asyncio thread that owns the fleet."""

    name = "ros"

    def __init__(
        self,
        *,
        allowed_robots: set[str] | None = None,
        allowed_hardware: set[str] | None = None,
        discovery_period_s: float = 0.5,
    ):
        self._allowed_robots = set(allowed_robots) if allowed_robots is not None else None
        self._allowed_hardware = set(allowed_hardware) if allowed_hardware is not None else None
        self._discovery_period_s = discovery_period_s
        self._loop = None
        self._node = None
        self._executor = None
        self._thread = None
        self._discovery_timer = None
        self._attached: set[str] = set()
        self._clients: dict[str, object] = {}
        self._subs: list[object] = []
        self._camera_subs: dict[tuple[str, str], object] = {}
        self._fixed_camera_subs: dict[str, object] = {}
        self._site_text = ""
        self._heard_at: dict[str, float] = {}

    async def start(self, fleet: Fleet):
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
        self._action_client_cls = ActionClient
        self._msg_string = String
        self._msg_joint = JointState
        self._msg_image = Image
        self._qos_manifest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._qos_sensor = qos_profile_sensor_data
        self._context = Context()
        rclpy.init(context=self._context)
        try:
            self._node = Node("rharness_client", context=self._context)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            self._subs.append(self._node.create_subscription(TFMessage, "/tf", self._on_tf, 10))
            self._subs.append(
                self._node.create_subscription(
                    String,
                    ENVIRONMENT_TOPIC,
                    lambda message: self._deliver(fleet.change, message.data),
                    10,
                )
            )
            self._subs.append(
                self._node.create_subscription(String, ENTITIES_TOPIC, self._on_entities, 10)
            )
            self._subs.append(
                self._node.create_subscription(
                    String, SITE_TOPIC, self._on_site, self._qos_manifest
                )
            )
            self._subs.append(
                self._node.create_subscription(String, READINGS_TOPIC, self._on_readings, 10)
            )
            self._discover_robots()
            self._discovery_timer = self._node.create_timer(
                self._discovery_period_s, self._discover_robots
            )
            self._thread = threading.Thread(
                target=self._executor.spin, name="rharness-ros", daemon=True
            )
            self._thread.start()
        except BaseException:
            await self.close()
            raise

    def _discover_robots(self) -> None:
        if self._node is None:
            return
        for topic, types in self._node.get_topic_names_and_types():
            match = _MANIFEST_TOPIC_RE.match(topic)
            if not match or "std_msgs/msg/String" not in types:
                continue
            robot = match.group(1)
            if self._allowed_robots is not None and robot not in self._allowed_robots:
                continue
            if robot not in self._attached:
                self._attach_robot(robot)

    def _attach_robot(self, robot: str) -> None:
        self._attached.add(robot)
        self._clients[robot] = self._action_client_cls(
            self._node, self._action, f"/{robot}/execute_skill"
        )
        self._subs.append(
            self._node.create_subscription(
                self._msg_string,
                f"/{robot}/s1_manifest",
                partial(self._on_manifest, robot),
                self._qos_manifest,
            )
        )
        self._subs.append(
            self._node.create_subscription(
                self._msg_joint,
                f"/{robot}/joint_states",
                partial(self._on_joints, robot),
                self._qos_sensor,
            )
        )

    def _sync_cameras(self, robot: str, cameras: list[str]) -> None:
        if self._node is None:
            return
        desired = {(robot, cam) for cam in cameras}
        existing = {key for key in self._camera_subs if key[0] == robot}
        for key in existing - desired:
            sub = self._camera_subs.pop(key)
            self._node.destroy_subscription(sub)
        for key in desired - existing:
            _, cam = key
            self._camera_subs[key] = self._node.create_subscription(
                self._msg_image,
                f"/{robot}/{cam}/image_raw",
                partial(self._on_image, robot, cam),
                self._qos_sensor,
            )

    async def close(self):
        self._loop = None
        if self._executor is not None:
            await asyncio.to_thread(self._executor.shutdown)
            self._executor = None
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join)
            self._thread = None
        if self._node is not None:
            if self._discovery_timer is not None:
                self._node.destroy_timer(self._discovery_timer)
                self._discovery_timer = None
            for sub in self._camera_subs.values():
                self._node.destroy_subscription(sub)
            self._camera_subs.clear()
            for sub in self._fixed_camera_subs.values():
                self._node.destroy_subscription(sub)
            self._fixed_camera_subs.clear()
            self._site_text = ""
            for sub in self._subs:
                self._node.destroy_subscription(sub)
            self._subs.clear()
            for client in self._clients.values():
                client.destroy()
            self._clients.clear()
            self._attached.clear()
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
        if len(message.data) > _MAX_PAYLOAD_BYTES:
            return
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict) or data.get("id") != robot:
                return
            if self._allowed_robots is not None and robot not in self._allowed_robots:
                return
            if (
                self._allowed_hardware is not None
                and data.get("hardware") not in self._allowed_hardware
            ):
                return
            stamp = data.pop("heartbeat_unix_s", None)
            status = data.pop("status", None)
            raw_zones = data.pop("occupied_zones", None)
            if status not in ("ready", "busy") or type(stamp) not in (int, float):
                return
            if not math.isfinite(stamp) or abs(time.time() - stamp) > _MANIFEST_MAX_AGE_S:
                return
            occupied_zones = None
            if raw_zones is not None:
                if not isinstance(raw_zones, list) or not all(
                    isinstance(z, str) and z.isidentifier() and z.isascii() for z in raw_zones
                ):
                    return
                occupied_zones = tuple(raw_zones)
            manifest = Manifest.model_validate(data)
        except (ValueError, OverflowError, RecursionError):
            return
        self._sync_cameras(robot, manifest.cameras)
        self._deliver(self._register, manifest, occupied_zones)

    def _register(self, manifest: Manifest, occupied_zones: tuple[str, ...] | None = None):
        self._heard_at[manifest.id] = asyncio.get_running_loop().time()
        self._fleet.register(manifest)
        if occupied_zones is not None:
            self._fleet.observe(manifest.id, occupied_zones=occupied_zones)

    def _on_entities(self, message):
        if len(message.data) > _MAX_PAYLOAD_BYTES:
            return
        try:
            raw = json.loads(message.data)
            if not isinstance(raw, list):
                return
            entities = [Entity.model_validate(item) for item in raw]
        except (ValueError, OverflowError, RecursionError):
            return
        self._deliver(self._fleet.set_entities, entities, namespace="ros")

    def _on_joints(self, robot, message):
        if len(message.name) != len(message.position):
            return
        if not all(math.isfinite(position) for position in message.position):
            return
        joints = dict(zip(message.name, message.position, strict=True))
        self._deliver(self._fleet.observe, robot, joints=joints)

    def _on_tf(self, message):
        known = self._attached | (
            set(self._fleet.robots) if getattr(self, "_fleet", None) else set()
        )
        base_frames = {f"{robot}/base_link": robot for robot in known}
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

    def _on_site(self, message):
        """Install the published site. Repeats are ignored so sensor history survives them."""
        if len(message.data) > _MAX_SITE_BYTES or message.data == self._site_text:
            return
        try:
            site = Site.model_validate_json(message.data)
        except ValueError as error:
            _log.warning("Ignored an invalid site on %s: %s", SITE_TOPIC, error)
            return
        self._site_text = message.data
        self._deliver(self._install, site)
        cameras = {source.id for source in site.sensors if source.kind == "camera"}
        for name in self._fixed_camera_subs.keys() - cameras:
            self._node.destroy_subscription(self._fixed_camera_subs.pop(name))
        for name in cameras - self._fixed_camera_subs.keys():
            self._fixed_camera_subs[name] = self._node.create_subscription(
                self._msg_image,
                f"/rharness/sensors/{name}/image_raw",
                partial(self._on_fixed_image, name),
                self._qos_sensor,
            )

    def _install(self, site: Site):
        try:
            self._fleet.install(site, namespace="ros")
        except ValueError as error:
            _log.warning("Could not install the site from %s: %s", SITE_TOPIC, error)

    def _on_readings(self, message):
        if len(message.data) > _MAX_PAYLOAD_BYTES:
            return
        try:
            readings = json.loads(message.data)
        except (ValueError, RecursionError):
            return
        if isinstance(readings, list):
            for item in readings:
                if isinstance(item, dict) and isinstance(item.get("id"), str):
                    self._deliver(self._put, item["id"], item.get("value"), item.get("captured_at"))

    def _put(self, sensor, value, captured_at=None):
        """Store a number or a JPEG. An unknown, late or malformed sample is dropped."""
        store = self._fleet.sensors
        try:
            put = store.put_frame if isinstance(value, bytes) else store.put
            put(sensor, value, captured_at)
        except (KeyError, TypeError, ValueError) as error:
            _log.debug("Dropped a reading for %s: %s", sensor, error)

    def _on_fixed_image(self, sensor, message):
        if (jpeg := _to_jpeg(message)) is not None:
            self._deliver(self._put, sensor, jpeg)

    def _on_image(self, robot, camera, message):
        if (jpeg := _to_jpeg(message)) is not None:
            self._deliver(self._fleet.frame, robot, camera, jpeg)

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
            return Result(success=False, summary=f"No fresh ROS manifest from {robot}")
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
            data=_to_data(response.result.data_json),
            image=bytes(response.result.image_jpeg) or None,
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
