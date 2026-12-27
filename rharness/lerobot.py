"""Low-cost arms that LeRobot can drive, described by a settings file instead of a driver.

LeRobot only passes joint positions to the motors and back. It plans no paths, avoids nothing and
has no stop command. So this backend leads the joints in small steps, never far ahead of where they
measure, stops an arm by holding it where it is, and believes only the joint readings.

``python -m rharness.lerobot my_arm.json`` prints the joints, to teach the stations. It moves
nothing.
"""

from __future__ import annotations

import asyncio
import contextlib
import importlib
import json
import math
import os
import sys
from collections.abc import Callable, Iterable
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from itertools import combinations
from pathlib import Path
from typing import TYPE_CHECKING, ClassVar, Literal, Self

from pydantic import Field, JsonValue, model_validator

from . import stations
from .contracts import Contract, Name, StopUnconfirmed
from .stations import Arm, Joints, StationBackend, StationSettings, Step, Stopped

if TYPE_CHECKING:
    from .fleet import Fleet

# All distances are in the units that LeRobot gives a joint, which are degrees on most arms.
TICK_S = 1 / 30
CALL_S, CONNECT_S = 1.0, 15.0
READ_TRIES = 3  # These buses drop a reading now and then.
LOST_S = 1.0  # Without readings for this long, a moving arm is lost.
FRESH_S = 0.2  # An older reading is no place to hold a moving arm at.
# A joint is never told to be further ahead than this. If it stays that far behind for this long,
# something holds it.
LEAD, BLOCKED_S = 10.0, 1.0
GRIP_LEAD, GRIP_BLOCKED_S = 3.0, 0.5
# Small servos stop short under load, so an arm that stands still is corrected by what it missed,
# this many times and this far.
CORRECTIONS, MAX_TRIM = 6, 8.0
# Reaching into a station, an arm may land on something. Then a correction is a push, and the arm
# jumps that far once the thing gives way. So it may press on only this much more than before.
LEAN = 3.0
MAX_TOLERANCE = 2.5

# The drivers whose readings and stops have been checked in LeRobot's source, and their packages.
PACKAGES = {
    "so100_follower": "so_follower",
    "so101_follower": "so_follower",
    "koch_follower": "koch_follower",
    "openarm_follower": "openarm_follower",
}
# LeRobot repeats the last reading of a CAN motor that does not answer, and it can only connect to
# these arms by letting go of them.
CAN = {"openarm_follower"}


class Driver(Contract):
    """The arm as LeRobot knows it, with the same names as its ``--robot.`` options."""

    type: Literal["so100_follower", "so101_follower", "koch_follower", "openarm_follower"]
    port: str = Field(min_length=1)
    id: str = Field(pattern=r"^[A-Za-z0-9_.-]+$")  # Names the calibration file.
    options: dict[str, JsonValue] = Field(default_factory=dict)

    @model_validator(mode="after")
    def no_cameras(self) -> Self:
        if "cameras" in self.options:
            raise ValueError("this connector does not use cameras, so leave them out")
        return self

    def device(self) -> str:
        """One name for one port. macOS has two for each, and Linux adds links."""
        return os.path.realpath(self.port).replace("/dev/tty.", "/dev/cu.")

    def build(self):
        """LeRobot's robot, not connected yet."""
        try:
            importlib.import_module(f"lerobot.robots.{PACKAGES[self.type]}")
            from draccus import ParsingError, decode  # LeRobot reads its own options with this.
            from lerobot.robots import RobotConfig, make_robot_from_config

            # An arm that is let go falls, so it holds on unless the settings say otherwise.
            options = {"disable_torque_on_disconnect": False, **self.options}
            try:
                config = decode(
                    RobotConfig.get_choice_class(self.type),
                    {**options, "port": self.port, "id": self.id},
                )
            except ParsingError as error:
                raise ValueError(f"LeRobot refused robot.options: {error}") from error
            robot = make_robot_from_config(config)
        except ImportError as error:
            raise RuntimeError(
                f"The LeRobot backend needs LeRobot with support for your motors ({error}). "
                "See docs/lerobot.md."
            ) from error
        if not robot.calibration:
            raise ValueError(
                f"no calibration at {robot.calibration_fpath}. Run lerobot-calibrate "
                f"--robot.type={self.type} --robot.port={self.port} --robot.id={self.id}"
            )
        return robot


class Gripper(Contract):
    """The joint that opens and closes. Its positions are in LeRobot's units, often 0 to 100."""

    joint: str = "gripper"
    open: float
    closed: float
    speed: float = Field(default=30.0, gt=0, le=200)
    # How far past the surface of an object the gripper aims while it holds it.
    squeeze: float = Field(default=0.5, ge=0, le=10)

    @model_validator(mode="after")
    def moves(self) -> Self:
        if self.open == self.closed:
            raise ValueError("a gripper needs different open and closed positions")
        return self


class Station(Contract):
    """A place the arm works at, with a value for every joint except the gripper's.

    With an ``approach``, the arm enters and leaves the station only through that position.
    """

    label: str = Field(default="", max_length=128)
    at: Joints = Field(min_length=1)
    approach: Joints | None = None


class ArmSettings(StationSettings):
    policy: ClassVar[str] = "LeRobot"
    travel: ClassVar[str] = (
        "All joints move at once, straight to their new values. Nothing avoids obstacles or other "
        "robots on the way."
    )

    robot: Driver
    # How fast the fastest joint moves, in its units per second.
    speed: float = Field(default=20.0, gt=0, le=90)
    approach_speed: float = Field(default=10.0, gt=0, le=90)
    # How close every joint must be to have arrived.
    tolerance: float = Field(default=1.0, gt=0, le=MAX_TOLERANCE)
    gripper: Gripper | None = None
    stations: dict[Name, Station] = Field(min_length=1, max_length=64)

    @model_validator(mode="after")
    def distinct(self) -> Self:
        """Every position must name the same joints, and be far enough from the others to tell."""
        positions = [
            (name, position)
            for name, station in self.stations.items()
            for position in (station.at, station.approach)
            if position is not None
        ]
        joints = positions[0][1].keys()
        if self.gripper and self.gripper.joint in joints:
            raise ValueError(f"{self.gripper.joint} is the gripper, so leave it out of stations")
        for name, position in positions:
            if odd := joints ^ position.keys():
                raise ValueError(f"{name}: {', '.join(sorted(odd))} is not in every position")
        for (one, first), (other, second) in combinations(positions, 2):
            if max(abs(first[j] - second[j]) for j in joints) <= _Arm.at_station:
                what = f"{one} and its approach" if one == other else f"{one} and {other}"
                raise ValueError(
                    f"{what} are within {_Arm.at_station:g} of each other, too close to tell apart"
                )
        return self


@dataclass
class _Arm(Arm):
    at_station: ClassVar[float] = 3.0
    on_approach: ClassVar[float] = 6.0

    robot: object = None  # LeRobot's.
    worker: ThreadPoolExecutor = None  # LeRobot blocks, and allows one call at a time.
    lock: asyncio.Lock = field(default_factory=asyncio.Lock)
    open: bool = False
    opened: bool = False  # Has been open before.
    # What the motors were last told, and how much of that is only to make up for the load.
    command: Joints = field(default_factory=dict)
    trim: Joints = field(default_factory=dict)
    ranges: dict[str, tuple[float, float]] = field(default_factory=dict)
    limited: str = ""

    def names(self):
        return next(iter(self.stations.values()))[0].keys()

    def every(self) -> list[str]:
        gripper = self.settings.gripper
        return [*self.names(), *([gripper.joint] if gripper else [])]

    def arrived(self, joint: str) -> float:
        return self.settings.tolerance

    def shifted(self, before: Joints) -> float:
        return max(abs(self.joints[j] - before[j]) for j in before)


class LeRobotBackend(StationBackend):
    name = "lerobot"
    still = 0.25

    def __init__(self, arms: list[ArmSettings]):
        super().__init__([_Arm(a, a.manifest()) for a in arms])
        for what, values in (
            ("port", [a.robot.device() for a in arms]),
            ("robot.id, because it names the calibration", [a.robot.id for a in arms]),
        ):
            if len(set(values)) != len(arms):
                raise ValueError(f"every arm needs its own {what}")
        for arm in self._arms.values():
            arm.stations = {n: (s.at, s.approach) for n, s in arm.settings.stations.items()}
            arm.trim = dict.fromkeys(arm.names(), 0.0)
        self._tasks: list[asyncio.Task] = []

    @classmethod
    def from_files(cls, paths: list[Path]) -> Self:
        return cls([ArmSettings.model_validate_json(p.read_bytes()) for p in paths])

    async def start(self, fleet: Fleet) -> None:
        self._fleet = fleet
        for arm in self._arms.values():
            arm.robot = await asyncio.to_thread(arm.settings.robot.build)
            _check_joints(arm)
        for arm in self._arms.values():
            arm.worker = ThreadPoolExecutor(1, thread_name_prefix=f"rharness-{arm.settings.id}")
        self._tasks = [asyncio.create_task(self._tend(arm)) for arm in self._arms.values()]

    async def close(self) -> None:
        for task in self._tasks:
            task.cancel()
        await asyncio.gather(*self._tasks, return_exceptions=True)
        self._tasks = []
        for arm in self._arms.values():
            if arm.open:
                arm.open = False
                with contextlib.suppress(Exception):
                    await self._call(arm, arm.robot.disconnect)
            if arm.worker:
                arm.worker.shutdown(wait=False)

    async def _call(self, arm: _Arm, function: Callable, *args, timeout_s: float = CALL_S):
        """Run a blocking call on the arm's own thread. Calls never overlap or change order."""
        async with asyncio.timeout(timeout_s):
            return await asyncio.get_running_loop().run_in_executor(arm.worker, function, *args)

    async def _waiting_for(self, arm: _Arm, *, again: bool = False) -> str | None:
        loop, port = asyncio.get_running_loop(), arm.settings.robot.port
        async with arm.lock:
            if not arm.busy:  # Otherwise the task reads the joints.
                if not arm.open and (problem := await self._connect(arm)):
                    return problem
                for _ in range(READ_TRIES):
                    try:
                        await self._read(arm)
                        return None
                    except Exception as error:
                        problem = f"no joint readings on {port}: {_brief(error)}"
                    await asyncio.sleep(TICK_S)
                if again:
                    return problem
                if loop.time() - arm.heard > stations.JOINTS_MAX_AGE_S:
                    await self._drop(arm)
                    return problem
            if loop.time() - arm.heard > stations.JOINTS_MAX_AGE_S:
                return f"no joint readings on {port}"
        return None

    async def _connect(self, arm: _Arm) -> str | None:
        driver = arm.settings.robot
        if arm.opened and driver.type in CAN:
            return "the connection was lost. Support the arm, then restart rharness"
        try:
            goal = await self._call(arm, _open, driver.type, arm.robot, timeout_s=CONNECT_S)
            await self._read(arm)
            arm.command = goal if goal else dict(arm.joints)
            if not goal:
                await self._send(arm, arm.command)
        except Exception as error:
            await self._drop(arm)
            return f"cannot connect on {driver.port}: {_brief(error)}"
        arm.trim = {j: _within(arm.command[j] - arm.joints[j]) for j in arm.names()}
        arm.open = arm.opened = True
        return None

    async def _drop(self, arm: _Arm) -> None:
        """Close the port without letting go of the arm."""
        arm.open = False
        with contextlib.suppress(Exception):
            await self._call(arm, arm.robot.bus.disconnect, False)

    async def _read(self, arm: _Arm) -> None:
        asked = asyncio.get_running_loop().time()
        kind = arm.settings.robot.type
        arm.joints = await self._call(arm, _read_joints, kind, arm.robot, arm.every())
        arm.heard = asked

    async def _listen(self, arm: _Arm) -> None:
        """Read the joints. A bad reading now and then is skipped."""
        await asyncio.sleep(TICK_S)
        try:
            await self._read(arm)
        except Exception as error:
            if asyncio.get_running_loop().time() - arm.heard > LOST_S:
                raise StopUnconfirmed(
                    f"No joint readings from {arm.settings.id}: {_brief(error)}"
                ) from error

    async def _send(self, arm: _Arm, command: Joints) -> None:
        arm.command = command
        action = {f"{joint}.pos": value for joint, value in command.items()}
        for joint, (low, high) in arm.ranges.items():
            action[f"{joint}.pos"] = max(low, min(high, command[joint]))
        sent = await self._call(arm, arm.robot.send_action, action)
        cut = [j for j, value in command.items() if abs(sent[f"{j}.pos"] - value) > 0.01]
        arm.limited = f". The arm's own limits hold back {', '.join(cut)}" if cut else ""

    async def _hold(self, arm: _Arm, joints: Iterable[str]) -> None:
        """Stop some joints where they measure. The others keep their command.

        So a gripper keeps its squeeze while the arm stops. Without a fresh reading, the last
        command stands, and it is never far ahead.
        """
        if asyncio.get_running_loop().time() - arm.heard <= FRESH_S:
            here = {j: arm.joints[j] + arm.trim.get(j, 0.0) for j in joints}
            await self._send(arm, {**arm.command, **here})

    async def _drive(
        self,
        arm: _Arm,
        target: Joints,
        speed: float,
        lead: float,
        patience_s: float,
        cancel: asyncio.Event,
    ) -> str | None:
        """Lead some joints to a new command, step by step. Return why they cannot follow."""
        loop = asyncio.get_running_loop()
        last = kept_up = loop.time()
        while not cancel.is_set():
            before = arm.heard
            await self._listen(arm)
            now = loop.time()
            # A pause in the readings must not turn into a jump.
            step, last = speed * min(now - last, 2 * TICK_S), now
            if arm.heard == before:
                continue
            behind = {j: abs(arm.command[j] - arm.trim.get(j, 0) - arm.joints[j]) for j in target}
            worst = max(behind, key=behind.get)
            if behind[worst] > lead:
                if now - kept_up > patience_s:
                    return f"{worst} is held {behind[worst]:.1f} short of where it should be by now"
                continue
            kept_up = now
            gaps = {j: target[j] - arm.command[j] for j in target}
            longest = max(map(abs, gaps.values()))
            if not longest:
                return None
            part = step / longest
            following = {j: arm.command[j] + part * gap for j, gap in gaps.items()}
            await self._send(arm, {**arm.command, **(following if part < 1 else target)})
        raise Stopped

    async def _move(self, arm: _Arm, step: Step, cancel: asyncio.Event) -> str | None:
        settings, trim = arm.settings, arm.trim
        speed = settings.approach_speed if step.close else settings.speed
        if step.lost:
            speed = min(settings.speed, settings.approach_speed)
        if step.inside:
            arm.inside = step.station
        stopped = None
        try:
            problem = await self._arrive(arm, step.target, speed, cancel, gently=step.inside)
        except Stopped as request:
            problem = stopped = request
        if not problem:
            arm.inside = step.station if step.inside else None
            return None
        # Whatever it leaned on may have shaped the newest correction, so go back to the last one.
        problem, arm.trim = f"{problem}{arm.limited}", trim
        await self._hold(arm, step.target)
        await self._confirm_still(arm)
        if stopped:
            raise stopped
        return problem

    async def _arrive(
        self, arm: _Arm, target: Joints, speed: float, cancel: asyncio.Event, *, gently: bool
    ) -> str | None:
        """Drive to a position, and correct the command until the joints measure as there."""
        bounds = _bounds(arm, target) if gently else dict.fromkeys(target, (-MAX_TRIM, MAX_TRIM))
        for _ in range(CORRECTIONS):
            command = {j: value + arm.trim[j] for j, value in target.items()}
            if held := await self._drive(arm, command, speed, LEAD, BLOCKED_S, cancel):
                return f"{held}, so something may be in the way"
            await self._confirm_still(arm)
            if not (missed := arm.missed(target)):
                return None
            trim = {j: arm.trim[j] + target[j] - arm.joints[j] for j in target}
            trim = {j: max(low, min(high, trim[j])) for j, (low, high) in bounds.items()}
            if trim == arm.trim:
                break
            arm.trim = trim
        return f"the arm stopped, but {missed}, so something may be in the way"

    async def _grip(self, arm: _Arm, position: float, cancel, data: dict) -> str | None:
        gripper = arm.settings.gripper
        joint, closing = gripper.joint, position == gripper.closed
        try:
            await self._drive(
                arm, {joint: position}, gripper.speed, GRIP_LEAD, GRIP_BLOCKED_S, cancel
            )
        except Stopped:
            await self._hold(arm, [joint])
            await self._confirm_still(arm)
            raise
        await self._confirm_still(arm)
        here, stroke = arm.joints[joint], gripper.closed - gripper.open
        reached = abs(here - position) <= stations.OPENED * abs(stroke)
        if not reached:
            # Ease off at once, because a small servo that keeps pushing overheats or gives up.
            # On an object, keep a light squeeze.
            squeeze = math.copysign(gripper.squeeze, stroke) if closing else 0
            await self._send(arm, {**arm.command, joint: here + squeeze})
        data["gripper"] = {
            "position": round(here, 2),
            "stalled": closing and not reached,
            "reached_goal": reached,
        }
        return None if closing or reached else f"the gripper did not open{arm.limited}"


def _bounds(arm: _Arm, target: Joints) -> dict[str, tuple[float, float]]:
    """How far each correction may go while reaching in: freely against the way it moves only.

    What it needed outside the station counts as sag. A joint that hardly moves has no direction,
    so both ways are limited.
    """
    bounds = {}
    for joint, trim in arm.trim.items():
        way = target[joint] - arm.joints[joint]
        low = max(-MAX_TRIM, min(trim, 0) - LEAN) if way < 1 else -MAX_TRIM
        high = min(MAX_TRIM, max(trim, 0) + LEAN) if way > -1 else MAX_TRIM
        bounds[joint] = (low, high)
    return bounds


def _within(trim: float) -> float:
    return max(-MAX_TRIM, min(MAX_TRIM, trim))


def _check_joints(arm: _Arm) -> None:
    """Refuse settings that do not match the joints that LeRobot moves."""
    kind, features = arm.settings.robot.type, arm.robot.action_features
    if odd := [name for name in features if not name.endswith(".pos")]:
        raise ValueError(f"{arm.settings.id}: {kind} also expects {', '.join(odd)}")
    joints, named = {name.removesuffix(".pos") for name in features}, set(arm.every())
    if missing := joints - named:
        raise ValueError(f"{arm.settings.id}: no value for {', '.join(sorted(missing))}")
    if extra := named - joints:
        raise ValueError(f"{arm.settings.id}: {', '.join(sorted(extra))} not in {kind}")
    arm.ranges, gripper = _ranges(kind, arm.robot), arm.settings.gripper
    positions = [(name, position) for name, both in arm.stations.items() for position in both]
    if gripper:
        positions += [("gripper", {gripper.joint: at}) for at in (gripper.open, gripper.closed)]
    for name, position in positions:
        if outside := _outside(arm.ranges, position or {}):
            raise ValueError(f"{arm.settings.id}, {name}: {', '.join(outside)}")


def _open(kind: str, robot) -> Joints | None:
    """Connect, and return what the motors aim for, if they can tell.

    LeRobot's own ``connect`` switches the motors off while it configures them, so a raised arm
    would drop. An arm that already holds itself up is left as it is.
    """
    if kind in CAN:
        robot.connect(calibrate=False)
        return None
    bus = robot.bus
    bus.connect()
    if not robot.is_calibrated:
        raise ValueError(
            f"the motors do not have the calibration in {robot.calibration_fpath}. "
            "Run lerobot-calibrate again"
        )
    holding = bus.sync_read("Torque_Enable", normalize=False, num_retry=2)
    free = [motor for motor, on in holding.items() if not on]
    if free:
        try:
            # Aim for where they are, or they would jump to an old goal, which after a power cut is
            # far outside the arm's range. On an SO-101 this write also switches them on.
            here = bus.sync_read("Present_Position", free, normalize=False, num_retry=2)
            if PACKAGES[kind] == "so_follower":
                # A motor that is asked to leave its range reports an error for the next 2 s, and
                # LeRobot then takes every write to it for a failure.
                can = robot.calibration
                here = {
                    motor: max(can[motor].range_min, min(can[motor].range_max, at))
                    for motor, at in here.items()
                }
            bus.sync_write("Goal_Position", here, normalize=False)
            # No motor confirms that write.
            here = bus.sync_read("Present_Position", free, num_retry=2)
            goal = bus.sync_read("Goal_Position", free, num_retry=2)
            if far := [motor for motor in free if abs(goal[motor] - here[motor]) > MAX_TRIM]:
                raise ConnectionError(
                    f"{', '.join(far)} would jump, so the motors stay switched off. Move the arm "
                    "by hand to well within its range"
                )
            if len(free) == len(holding):
                robot.configure()
            else:
                bus.enable_torque(free)
        except Exception:
            # As limp as they were, so that the next try starts over.
            bus.sync_write("Torque_Enable", dict.fromkeys(free, 0), normalize=False)
            raise
    return bus.sync_read("Goal_Position", num_retry=2)


def _ranges(kind: str, robot) -> dict[str, tuple[float, float]]:
    """How far each joint can be driven, where the motors themselves keep to the calibration."""
    if PACKAGES[kind] != "so_follower":
        return {}
    ranges = {}
    for joint, motor in robot.bus.motors.items():
        found, unit = robot.calibration[joint], motor.norm_mode.value
        turn = robot.bus.model_resolution_table[motor.model] - 1
        half = 100.0
        if unit == "degrees":  # Less one step of the motor, so that rounding stays inside.
            half = ((found.range_max - found.range_min) / 2 - 1) * 360 / turn
        ranges[joint] = (0 if unit == "range_0_100" else -half, half)
    return ranges


def _outside(ranges: dict[str, tuple[float, float]], position: Joints) -> list[str]:
    return [
        f"{joint} only goes from {low:.1f} to {high:.1f}"
        for joint, (low, high) in ranges.items()
        if joint in position and not low <= position[joint] <= high
    ]


def _read_joints(kind: str, robot, joints: list[str]) -> Joints:
    if kind in CAN:
        # Asked one at a time, a motor that does not answer raises an error.
        found = {f"{joint}.pos": robot.bus.read("Present_Position", joint) for joint in joints}
    else:
        found = robot.get_observation()
    readings = {joint: float(found.get(f"{joint}.pos", math.nan)) for joint in joints}
    if bad := [joint for joint, value in readings.items() if not math.isfinite(value)]:
        raise ValueError(f"no usable reading from {', '.join(bad)}")
    return readings


def _brief(error: Exception) -> str:
    """LeRobot explains some errors over many lines. The first ones say what is wrong."""
    text = " ".join(str(error).split()) or type(error).__name__
    return text if len(text) <= 300 else f"{text[:300]}…"


def teach(path: Path, ask: Callable[[str], str] = input) -> None:
    """Print the joints whenever somebody presses Enter. This never moves the arm."""
    driver = Driver.model_validate(json.loads(path.read_text())["robot"])
    robot = driver.build()
    joints = [name.removesuffix(".pos") for name in robot.action_features]
    ranges = _ranges(driver.type, robot)
    robot.bus.connect()
    try:
        if driver.type not in CAN and any(
            robot.bus.sync_read("Torque_Enable", normalize=False, num_retry=2).values()
        ):
            print("The motors are on, so you cannot move the arm by hand. To free it, support it")
            print("and cut its power for a moment.")
        while True:
            ask("Move the arm by hand, then press Enter (Ctrl+C ends): ")
            readings = _read_joints(driver.type, robot, joints)
            shown = {joint: round(value, 1) for joint, value in readings.items()}
            print(json.dumps(shown))
            if outside := _outside(ranges, shown):
                print(f"The motors cannot reach this: {', '.join(outside)}.")
    finally:
        robot.bus.disconnect(False)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: python -m rharness.lerobot my_arm.json")
    with contextlib.suppress(KeyboardInterrupt, EOFError):
        teach(Path(sys.argv[1]))
