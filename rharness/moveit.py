"""Arms that already run MoveIt 2, described by a settings file instead of a driver.

MoveIt plans the paths and avoids collisions. This backend turns named stations into skills, and
confirms from the joint readings that the arm arrived or stopped. It needs only ``moveit_msgs``
and ``control_msgs``, not the ``rharness_interfaces`` overlay.
"""

from __future__ import annotations

import asyncio
import logging
import math
import threading
from collections.abc import Callable
from dataclasses import dataclass, field
from functools import partial
from pathlib import Path
from types import SimpleNamespace
from typing import TYPE_CHECKING, Self
from xml.etree import ElementTree

from pydantic import Field, model_validator

from .contracts import Contract, Manifest, Name, Result, Skill, StopUnconfirmed
from .ros import _as_async_future

if TYPE_CHECKING:
    from .fleet import Fleet

Joints = dict[str, float]

HEARTBEAT_S = 0.5
JOINTS_MAX_AGE_S = 1.0
# The harness allows 4 s to confirm a stop. MoveIt cannot cancel while it plans, so planning
# must also fit in here.
STOP_S = 3.5
MAX_PLANNING_S = 2.5
READ_S = 2.0
# An arm is still when no joint moves this far (rad or m) between readings this far apart.
STILL, STILL_S = 0.002, 0.2
# How close every joint must be (rad or m) to have arrived, and how close to recognise a station
# or the path between a station and its approach.
ARRIVED, ARRIVED_SLIDING = 0.01, 0.005
AT_STATION, ON_APPROACH = 0.05, 0.1
GOAL_TOLERANCE = 0.001
ALREADY_THERE = 0.005
# An open gripper is this close to its open position, as a fraction of its stroke.
OPENED = 0.1
VALIDATOR = "default_planning_response_adapters/ValidateSolution"

_log = logging.getLogger(__name__)


class Gripper(Contract):
    """A gripper with a ``control_msgs/action/GripperCommand`` server."""

    action: str = Field(pattern=r"^/[a-zA-Z0-9_/]+$")
    open: float
    closed: float
    max_effort: float = Field(ge=0)


class Station(Contract):
    """A place the arm works at. Each position is a MoveIt named state or a value per joint.

    With an ``approach``, the arm enters and leaves the station only through that position.
    """

    label: str = Field(default="", max_length=128)
    at: str | Joints
    approach: str | Joints | None = None


class ArmSettings(Contract):
    id: Name
    hardware: str = Field(min_length=1, max_length=128)
    group: str = Field(min_length=1)
    namespace: str = Field(default="", pattern=r"^(/[a-zA-Z][a-zA-Z0-9_]*)*$")
    # Fractions of the speed and acceleration limits in the MoveIt configuration.
    speed: float = Field(default=0.1, gt=0, le=1)
    approach_speed: float = Field(default=0.1, gt=0, le=1)
    planning_time_s: float = Field(default=2.0, gt=0, le=MAX_PLANNING_S)
    # "pipeline/planner", such as "pilz_industrial_motion_planner/LIN". Empty is MoveIt's default.
    planner: str = Field(default="", pattern=r"^([^/]+/[^/]*)?$")
    approach_planner: str = Field(default="", pattern=r"^([^/]+/[^/]*)?$")
    ratings: list[Name] = Field(default_factory=list, max_length=16)
    gripper: Gripper | None = None
    stations: dict[Name, Station] = Field(min_length=1, max_length=64)

    @model_validator(mode="after")
    def reachable(self) -> Self:
        if self.gripper and not any(s.approach for s in self.stations.values()):
            raise ValueError("a gripper needs at least one station with an approach")
        return self

    def manifest(self) -> Manifest:
        everywhere = list(self.stations)
        workable = [name for name, s in self.stations.items() if s.approach is not None]
        skills = [
            _skill(
                "move_to",
                "Move to a station and stay there. At a station with an approach, stop at the "
                "approach. MoveIt plans a path clear of the obstacles it knows about.",
                self,
                everywhere,
            )
        ]
        if self.gripper:
            skills += [
                _skill(
                    "pick",
                    "Open the gripper at the approach, reach into the station, close the gripper "
                    "and back out. Opening drops whatever the arm already holds. The result says "
                    "whether the gripper stopped on something, which does not prove what it holds.",
                    self,
                    workable,
                ),
                _skill(
                    "place",
                    "Reach into the station, open the gripper and back out. This does not check "
                    "that the arm held anything.",
                    self,
                    workable,
                ),
            ]
        return Manifest(
            id=self.id,
            hardware=self.hardware,
            policy="MoveIt 2",
            ratings=self.ratings,
            skills=skills,
        )


def _skill(name: str, description: str, arm: ArmSettings, stations: list[str]) -> Skill:
    labels = "; ".join(f"{s}: {arm.stations[s].label}" for s in stations if arm.stations[s].label)
    station = {"type": "string", "enum": stations}
    if labels:
        station["description"] = labels
    return Skill(
        name=name,
        description=description,
        params_schema={
            "type": "object",
            "properties": {"station": station},
            "required": ["station"],
            "additionalProperties": False,
        },
        zone_param="station",
    )


def read_group(urdf: str, srdf: str, group: str) -> tuple[dict[str, str], dict[str, Joints]]:
    """The joints that MoveIt moves in a group with their types, and the group's named states."""
    semantic, robot = ElementTree.fromstring(srdf), ElementTree.fromstring(urdf)
    groups = {g.get("name"): g for g in semantic.findall("group")}
    if group not in groups:
        raise ValueError(f"MoveIt has no group {group!r}. It has {', '.join(sorted(groups))}")
    above = {j.find("child").get("link"): j for j in robot.findall("joint")}
    by_name = {j.get("name"): j for j in robot.findall("joint")}
    passive = {j.get("name") for j in semantic.iter("passive_joint")}

    def members(element):
        for part in element:
            if part.tag == "joint" and part.get("name") in by_name:
                yield by_name[part.get("name")]
            elif part.tag == "link" and part.get("name") in above:
                yield above[part.get("name")]
            elif part.tag == "group":
                yield from members(groups[part.get("name")])
            elif part.tag == "chain":
                link = part.get("tip_link")
                while link != part.get("base_link") and link in above:
                    yield above[link]
                    link = above[link].find("parent").get("link")

    joints = {
        j.get("name"): j.get("type")
        for j in members(groups[group])
        if j.get("type") in ("revolute", "continuous", "prismatic")
        and j.find("mimic") is None
        and j.get("name") not in passive
    }
    states = {
        s.get("name"): {j.get("name"): float(j.get("value")) for j in s.findall("joint")}
        for s in semantic.findall("group_state")
        if s.get("group") == group
    }
    return joints, states


def resolve(
    settings: ArmSettings, joints: dict[str, str], states: dict[str, Joints]
) -> dict[str, tuple[Joints, Joints | None]]:
    """Every station as joint values. MoveIt would choose a value for a joint left out."""

    def values(name: str, position: str | Joints) -> Joints:
        if isinstance(position, str):
            if position not in states:
                known = ", ".join(sorted(states)) or "none"
                raise ValueError(f"{name}: MoveIt has no named state {position!r}. It has {known}")
            position = {j: v for j, v in states[position].items() if j in joints}
        if missing := joints.keys() - position.keys():
            raise ValueError(f"{name}: no value for {', '.join(sorted(missing))}")
        if extra := position.keys() - joints:
            raise ValueError(f"{name}: {', '.join(sorted(extra))} not in {settings.group}")
        return position

    return {
        name: (values(name, s.at), None if s.approach is None else values(name, s.approach))
        for name, s in settings.stations.items()
    }


class _Stopped(Exception):
    """The arm was asked to stop, and the action server confirmed that it ended the goal."""


@dataclass
class _Step:
    doing: str
    station: str
    target: Joints | None = None
    close: bool = False  # Between an approach and its station.
    lost: bool = False  # Starts from an unknown place.
    inside: bool = False  # Ends inside the station.
    grip: float | None = None


@dataclass
class _Arm:
    settings: ArmSettings
    manifest: Manifest
    mover: object = None
    gripper: object = None
    parameters: object = None
    urdf: str = ""
    stations: dict[str, tuple[Joints, Joints | None]] | None = None
    # The group's joints with their URDF types. ``joints`` also has any others on the topic.
    types: dict[str, str] = field(default_factory=dict)
    joints: Joints = field(default_factory=dict)
    heard: float = -math.inf
    checked: bool = False  # The MoveIt that runs now has the settings read below.
    waiting: str | None = None
    busy: bool = False
    # Stations the arm may be in, the one it reaches into, and where it was last left.
    zones: set[str] = field(default_factory=set)
    inside: str | None = None
    lost: bool = False
    parked: Joints | None = None

    def position(self) -> Joints:
        return {j: self.joints[j] for j in self.types}

    def gaps(self, start: Joints, end: Joints) -> Joints:
        """From one position to another. Only a continuous joint may be whole turns away."""
        gaps = {j: end[j] - start[j] for j in self.types}
        return {
            j: math.remainder(gap, math.tau) if self.types[j] == "continuous" else gap
            for j, gap in gaps.items()
        }

    def away(self, other: Joints) -> float:
        """The largest joint difference."""
        return max(map(abs, self.gaps(other, self.joints).values()))

    def missed(self, target: Joints) -> str | None:
        """The joint that is furthest from a target, if the arm has not arrived there."""
        over = {
            j: abs(gap)
            for j, gap in self.gaps(target, self.joints).items()
            if abs(gap) > (ARRIVED_SLIDING if self.types[j] == "prismatic" else ARRIVED)
        }
        worst = max(over, key=over.get, default=None)
        return worst and f"{worst} is {over[worst]:.3f} from its target"

    def station(self) -> str | None:
        """The station that the arm is at, or at the approach of."""
        for name, positions in self.stations.items():
            if any(p is not None and self.away(p) <= AT_STATION for p in positions):
                return name
        return None

    def reaching(self) -> str | None:
        """The station that the arm reaches into, also when it stopped half way."""
        near: dict[str, float] = {}
        for name, (at, approach) in self.stations.items():
            if approach is None or self.away(approach) <= AT_STATION < self.away(at):
                continue
            path, here = self.gaps(approach, at), self.gaps(approach, self.joints)
            length = sum(step * step for step in path.values())
            part = sum(here[j] * path[j] for j in path) / length if length else 0
            part = min(1, max(0, part))
            near[name] = self.away({j: approach[j] + part * path[j] for j in path})
        nearest = min(near, key=near.get, default=None)
        return nearest if nearest and near[nearest] <= ON_APPROACH else None


class MoveItBackend:
    name = "moveit"

    def __init__(self, arms: list[ArmSettings]):
        for what in ("id", "namespace"):
            values = [getattr(a, what) for a in arms]
            if len(set(values)) != len(values):
                # One move_group runs one goal at a time, so two arms cannot share it.
                raise ValueError(f"every arm needs its own {what}")
        grippers = [a.gripper.action for a in arms if a.gripper]
        if len(set(grippers)) != len(grippers):
            raise ValueError(
                "every arm needs its own gripper action. The namespace does not change it"
            )
        if not arms:
            raise ValueError("provide at least one arm")
        self._arms = {a.id: _Arm(a, a.manifest()) for a in arms}
        self._loop = self._node = self._executor = self._thread = self._context = None
        self._tasks: list[asyncio.Task] = []

    @classmethod
    def from_files(cls, paths: list[Path]) -> Self:
        return cls([ArmSettings.model_validate_json(p.read_bytes()) for p in paths])

    async def start(self, fleet: Fleet) -> None:
        try:
            import rclpy
            from action_msgs.msg import GoalStatus
            from control_msgs.action import GripperCommand
            from control_msgs.msg import GripperCommand as GripperTarget
            from moveit_msgs.action import MoveGroup
            from moveit_msgs.msg import (
                Constraints,
                JointConstraint,
                MotionPlanRequest,
                MoveItErrorCodes,
                PlanningOptions,
                PlanningScene,
                RobotState,
            )
            from rcl_interfaces.srv import GetParameters
            from rclpy.action import ActionClient
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
        except ImportError as error:
            raise RuntimeError(
                "The MoveIt backend requires ROS 2 Jazzy with moveit_msgs and control_msgs. "
                "See docs/moveit.md."
            ) from error
        self._fleet, self._loop = fleet, asyncio.get_running_loop()
        self._ros = SimpleNamespace(
            Constraints=Constraints,
            GetParameters=GetParameters,
            GoalStatus=GoalStatus,
            GripperCommand=GripperCommand,
            GripperTarget=GripperTarget,
            JointConstraint=JointConstraint,
            MotionPlanRequest=MotionPlanRequest,
            MoveGroup=MoveGroup,
            MoveItErrorCodes=MoveItErrorCodes,
            PlanningOptions=PlanningOptions,
            PlanningScene=PlanningScene,
            RobotState=RobotState,
        )
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._context = Context()
        rclpy.init(context=self._context)
        try:
            self._node = node = Node("rharness_moveit", context=self._context)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(node)
            for arm in self._arms.values():
                ns, gripper = arm.settings.namespace, arm.settings.gripper
                arm.mover = ActionClient(node, MoveGroup, f"{ns}/move_action")
                arm.parameters = node.create_client(
                    GetParameters, f"{ns}/move_group/get_parameters"
                )
                if gripper:
                    arm.gripper = ActionClient(node, GripperCommand, gripper.action)
                node.create_subscription(
                    JointState,
                    f"{ns}/joint_states",
                    partial(self._deliver, self._on_joints, arm),
                    qos_profile_sensor_data,
                )
                node.create_subscription(
                    String,
                    f"{ns}/robot_description",
                    partial(self._deliver, self._on_description, arm),
                    latched,
                )
            self._thread = threading.Thread(
                target=self._executor.spin, name="rharness-moveit", daemon=True
            )
            self._thread.start()
            self._tasks = [asyncio.create_task(self._tend(arm)) for arm in self._arms.values()]
        except BaseException:
            await self.close()
            raise

    async def close(self) -> None:
        for task in self._tasks:
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        self._tasks, self._loop = [], None
        if self._executor is not None:
            await asyncio.to_thread(self._executor.shutdown)
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join)
        if self._node is not None:
            for arm in self._arms.values():
                for client in (arm.mover, arm.gripper):
                    if client is not None:
                        client.destroy()
            self._node.destroy_node()
        if self._context is not None:
            self._context.try_shutdown()
        self._executor = self._thread = self._node = self._context = None

    def _deliver(self, callback: Callable, arm: _Arm, message) -> None:
        """Pass a message from the ROS thread to the asyncio thread that owns the fleet."""
        if (loop := self._loop) is not None:
            loop.call_soon_threadsafe(callback, arm, message)

    def _on_description(self, arm: _Arm, message) -> None:
        arm.urdf = message.data

    def _on_joints(self, arm: _Arm, message) -> None:
        if len(message.name) != len(message.position):
            return
        # Other devices, such as a gripper, may publish on the same topic, and ROS 2 control
        # reports a joint without a position sensor as NaN.
        positions = {
            joint: position
            for joint, position in zip(message.name, message.position, strict=True)
            if math.isfinite(position)
        }
        arm.joints.update(positions)
        if arm.types and arm.types.keys() <= positions.keys():
            arm.heard = asyncio.get_running_loop().time()

    async def _tend(self, arm: _Arm) -> None:
        """Keep a working arm online, and say what a missing one is waiting for."""
        while True:
            waiting = await self._waiting_for(arm)
            if not waiting:
                try:
                    self._fleet.register(arm.manifest)
                    self._report(arm)
                except Exception as error:  # Such as a name that another backend already uses.
                    waiting = str(error)
            if waiting != arm.waiting:
                arm.waiting = waiting
                if waiting:
                    _log.warning("%s is not ready: %s", arm.settings.id, waiting)
                    self._fleet.emit("robot", f"{arm.settings.id} not ready · {waiting}")
            await asyncio.sleep(HEARTBEAT_S)

    async def _waiting_for(self, arm: _Arm, *, again: bool = False) -> str | None:
        """What the arm lacks. ``again`` reads MoveIt's settings even if nothing seems to change."""
        ns = arm.settings.namespace
        if not arm.mover.server_is_ready():
            arm.checked = False  # It may come back with other settings.
            return f"no MoveIt at {ns}/move_action"
        if again or not arm.checked:
            if arm.busy:
                return "MoveIt restarted during a task"
            if problem := await self._read(arm):
                arm.checked = False
                return problem
        if asyncio.get_running_loop().time() - arm.heard > JOINTS_MAX_AGE_S:
            return f"no fresh joint positions on {ns}/joint_states"
        if arm.gripper is not None and not arm.gripper.server_is_ready():
            return f"no gripper at {arm.settings.gripper.action}"
        return None

    async def _read(self, arm: _Arm) -> str | None:
        """Read the joints, named states and planners from MoveIt. Return what is wrong with them."""
        ns = arm.settings.namespace
        if not arm.urdf:
            return f"no robot description on {ns}/robot_description"
        try:
            async with asyncio.timeout(READ_S):
                srdf = await self._parameter(arm, "robot_description_semantic")
                if not srdf:
                    return f"{ns}/move_group has no robot_description_semantic parameter"
                types, states = read_group(arm.urdf, srdf, arm.settings.group)
                stations = resolve(arm.settings, types, states)
                await self._check_planners(arm)
        except TimeoutError:
            return f"no answer from {ns}/move_group"
        except Exception as error:  # A robot description can be wrong in many ways.
            return str(error) if type(error) is ValueError else f"bad description: {error!r}"
        if types != arm.types:
            arm.heard = -math.inf
        if stations != arm.stations:
            arm.parked = None
        arm.types, arm.stations, arm.checked = types, stations, True
        return None

    async def _check_planners(self, arm: _Arm) -> None:
        """Refuse a planning pipeline that does not check its finished paths for collisions.

        Some planners, such as Pilz, ignore obstacles and leave this to a response adapter,
        which a MoveIt configuration can lack.
        """
        settings = arm.settings
        chosen = {settings.planner.partition("/")[0]}
        if any(s.approach is not None for s in settings.stations.values()):
            chosen.add(settings.approach_planner.partition("/")[0])
        for pipeline in sorted(chosen):
            pipeline = pipeline or await self._parameter(arm, "default_planning_pipeline")
            if not pipeline:
                raise ValueError(
                    "move_group names no default pipeline, so name one in the settings"
                )
            adapters = await self._parameter(arm, f"{pipeline}.response_adapters")
            if VALIDATOR not in (adapters or ()):
                raise ValueError(
                    f"the MoveIt pipeline {pipeline!r} is missing or does not check its paths for "
                    f"collisions. Add {VALIDATOR} to its response_adapters"
                )

    async def _parameter(self, arm: _Arm, name: str) -> str | list[str] | None:
        """One text parameter of move_group, or None if it has no such parameter."""
        request = self._ros.GetParameters.Request(names=[name])
        response = await _as_async_future(arm.parameters.call_async(request))
        if not response.values:
            return None
        value = response.values[0]
        return value.string_value or list(value.string_array_value) or None

    def _report(self, arm: _Arm) -> None:
        if not arm.busy and (arm.parked is None or arm.away(arm.parked) > AT_STATION):
            self._locate(arm)  # Just connected, or moved by somebody else.
        self._fleet.observe(
            arm.settings.id, joints=dict(arm.joints), occupied_zones=sorted(arm.zones)
        )

    def _locate(self, arm: _Arm) -> None:
        """Find the arm among its stations. Away from all of them, it may be in any."""
        arm.parked, arm.inside = arm.position(), arm.reaching()
        arm.zones, arm.lost = set(arm.stations), arm.inside is None
        self._settle(arm)

    def _settle(self, arm: _Arm) -> None:
        """An arm that stands still at a station holds only that one."""
        if name := arm.station():
            arm.zones, arm.lost = {name, arm.inside or name}, False

    def _steps(self, arm: _Arm, skill: str, station: str) -> list[_Step]:
        at, approach = arm.stations[station]
        steps = []
        if arm.inside:
            out = arm.stations[arm.inside][1]
            steps.append(_Step(f"Backing out of {arm.inside}", arm.inside, out, close=True))
        steps.append(_Step(f"Moving to {station}", station, approach or at, lost=arm.lost))
        if skill == "move_to":
            return steps
        reach = _Step(f"Reaching into {station}", station, at, close=True, inside=True)
        leave = _Step(f"Backing out of {station}", station, approach, close=True)
        settings = arm.settings
        opened = _Step("Opening the gripper", station, grip=settings.gripper.open)
        closed = _Step("Closing the gripper", station, grip=settings.gripper.closed)
        if skill == "pick":
            return [*steps, opened, reach, closed, leave]
        return [*steps, reach, opened, leave]

    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback: Callable[[float, str], None],
        cancel: asyncio.Event,
    ) -> Result:
        """Run one skill. The harness sets ``cancel`` at the deadline too."""
        arm, station = self._arms[robot], params["station"]
        # MoveIt can restart between two looks at it, so check the planners before every task.
        if problem := arm.waiting or await self._waiting_for(arm, again=True):
            return Result(success=False, summary=f"{robot} is not ready: {problem}")
        self._report(arm)
        data: dict = {}
        arm.busy = True
        arm.zones.add(station)
        self._report(arm)
        try:
            steps = self._steps(arm, skill, station)
            for index, step in enumerate(steps):
                if cancel.is_set():
                    raise _Stopped
                feedback(index / len(steps), step.doing)
                if step.target is None:
                    problem = await self._grip(arm, step.grip, cancel, data)
                else:
                    problem = await self._move(arm, step, cancel)
                if problem:
                    self._settle(arm)
                    summary = f"{step.doing} failed: {problem}. The arm is standing still"
                    return Result(success=False, summary=summary, data=data)
                # After backing out of another station, the arm still has to go to this one.
                arm.zones, arm.lost = {step.station, station}, False
        except _Stopped:
            self._settle(arm)
            return Result(success=False, summary="Stopped on request", data=data)
        finally:
            arm.busy = False
            arm.parked = arm.position()
            data["joints"] = {j: round(v, 4) for j, v in arm.parked.items()}
            self._report(arm)
        return Result(success=True, summary=_summary(skill, station, data), data=data)

    async def _move(self, arm: _Arm, step: _Step, cancel: asyncio.Event) -> str | None:
        """Move to a position. Return what went wrong, once the arm is measured to be still."""
        if step.inside:
            arm.inside = step.station
        if arm.away(step.target) > ALREADY_THERE:
            response = await self._call(arm, arm.mover, self._goal(arm, step), cancel)
            if response is None:
                return "MoveIt refused the goal"
            await self._confirm_still(arm)
            code = response.result.error_code
            if code.val != self._ros.MoveItErrorCodes.SUCCESS:
                return self._explain(code)
            if missed := arm.missed(step.target):
                return f"MoveIt reported success, but {missed}"
        arm.inside = step.station if step.inside else None
        return None

    def _goal(self, arm: _Arm, step: _Step):
        ros, settings = self._ros, arm.settings
        planner = settings.approach_planner if step.close else settings.planner
        speed = settings.approach_speed if step.close else settings.speed
        if step.lost:
            speed = min(settings.speed, settings.approach_speed)
        pipeline, _, planner = planner.partition("/")
        constraints = [
            ros.JointConstraint(
                joint_name=joint,
                position=float(value),
                tolerance_above=GOAL_TOLERANCE,
                tolerance_below=GOAL_TOLERANCE,
                weight=1.0,
            )
            for joint, value in step.target.items()
        ]
        # A diff keeps the scene and start state that MoveIt already tracks.
        return ros.MoveGroup.Goal(
            request=ros.MotionPlanRequest(
                group_name=settings.group,
                pipeline_id=pipeline,
                planner_id=planner,
                num_planning_attempts=1,
                allowed_planning_time=settings.planning_time_s,
                max_velocity_scaling_factor=speed,
                max_acceleration_scaling_factor=speed,
                start_state=ros.RobotState(is_diff=True),
                goal_constraints=[ros.Constraints(joint_constraints=constraints)],
            ),
            planning_options=ros.PlanningOptions(
                plan_only=False,
                planning_scene_diff=ros.PlanningScene(
                    is_diff=True, robot_state=ros.RobotState(is_diff=True)
                ),
            ),
        )

    def _explain(self, code) -> str:
        codes = self._ros.MoveItErrorCodes
        names = {v: n for n in dir(codes) if type(v := getattr(codes, n)) is int}
        name = names.get(code.val, f"error {code.val}").replace("_", " ").lower()
        detail = getattr(code, "message", "").strip().rstrip(".")
        return f"MoveIt reported {name}" + (f" ({detail})" if detail else "")

    async def _grip(self, arm: _Arm, position: float, cancel, data: dict) -> str | None:
        settings = arm.settings.gripper
        target = self._ros.GripperTarget(position=position, max_effort=settings.max_effort)
        goal = self._ros.GripperCommand.Goal(command=target)
        response = await self._call(arm, arm.gripper, goal, cancel)
        if response is None:
            return "the gripper refused the goal"
        result = response.result
        data["gripper"] = {
            "position": round(result.position, 4) if math.isfinite(result.position) else None,
            "stalled": bool(result.stalled),
            "reached_goal": bool(result.reached_goal),
        }
        done = response.status == self._ros.GoalStatus.STATUS_SUCCEEDED
        if position == settings.closed:
            # Some controllers abort when the fingers meet an object, as a pick should end.
            done = done or result.stalled
        else:
            # Others report success when the fingers jam, but then the gripper has not opened.
            gap, stroke = abs(result.position - position), abs(position - settings.closed)
            done = done and (result.reached_goal or gap <= OPENED * stroke)
        return None if done else "the gripper did not reach its position"

    async def _call(self, arm: _Arm, client, goal, cancel: asyncio.Event):
        """Run one ROS action to its end, or stop it. Never return while it may still run.

        Returns None if the server refused the goal.
        """
        robot = arm.settings.id
        try:
            accepted = _as_async_future(client.send_goal_async(goal))
        except Exception as error:
            raise StopUnconfirmed(f"Could not tell whether {robot} received a goal") from error

        async def finish():
            handle = await asyncio.shield(accepted)
            return await _as_async_future(handle.get_result_async()) if handle.accepted else None

        finished, stop = asyncio.create_task(finish()), asyncio.create_task(cancel.wait())
        try:
            await asyncio.wait((finished, stop), return_when=asyncio.FIRST_COMPLETED)
            if finished.done():
                return finished.result()
            deadline = asyncio.get_running_loop().time() + STOP_S
            # This also stops a goal that is accepted only after the deadline.
            accepted.add_done_callback(_cancel_goal)
            async with asyncio.timeout_at(deadline):
                await asyncio.shield(finished)
            await self._confirm_still(arm, deadline)
        except StopUnconfirmed:
            raise
        except Exception as error:
            raise StopUnconfirmed(f"No confirmation that {robot} stopped") from error
        finally:
            finished.cancel()
            stop.cancel()
        raise _Stopped

    async def _confirm_still(self, arm: _Arm, deadline: float | None = None) -> None:
        """Wait until fresh joint readings stop changing. MoveIt's word is not enough."""
        loop = asyncio.get_running_loop()
        deadline = deadline or loop.time() + STOP_S
        since, before = loop.time(), None
        while loop.time() < deadline:
            if arm.heard > since and (before is None or arm.heard - since >= STILL_S):
                if before is not None and arm.away(before) <= STILL:
                    return
                since, before = arm.heard, arm.position()
            await asyncio.sleep(0.02)
        raise StopUnconfirmed(f"The joint readings do not show that {arm.settings.id} stopped")


def _cancel_goal(accepted: asyncio.Future) -> None:
    if not accepted.cancelled() and not accepted.exception() and accepted.result().accepted:
        accepted.result().cancel_goal_async()


def _summary(skill: str, station: str, data: dict) -> str:
    if skill == "move_to":
        return f"At {station}"
    if skill == "place":
        return f"Opened the gripper at {station} and backed out"
    stalled = data["gripper"]["stalled"]
    found = "stopped on something" if stalled else "closed without meeting anything it could detect"
    return f"Reached into {station}. The gripper {found}"
