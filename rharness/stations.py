"""What the arm connectors share: stations named in a settings file, and the skills to work at them.

A connector only says how its arm moves and what the arm still waits for. Which zones the arm may
be in, and when it counts as arrived or stopped, is decided here from the joint readings.
"""

from __future__ import annotations

import asyncio
import logging
import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, ClassVar, Self

from pydantic import Field, model_validator

from .contracts import Contract, Manifest, Name, Result, Skill, StopUnconfirmed

if TYPE_CHECKING:
    from .fleet import Fleet

Joints = dict[str, float]

HEARTBEAT_S = 0.5
JOINTS_MAX_AGE_S = 1.0
STOP_S = 3.5  # The harness allows 4 s to confirm a stop.
STILL_S = 0.2  # An arm is still when readings this far apart agree.
# An open gripper is this close to its open position, as a fraction of its stroke.
OPENED = 0.1

_log = logging.getLogger(__name__)


class StationSettings(Contract):
    """One arm. A connector adds ``stations``, ``gripper`` and how to reach the arm."""

    policy: ClassVar[str]
    travel: ClassVar[str]  # What the agent should know about the way between stations.

    id: Name
    hardware: str = Field(min_length=1, max_length=128)
    ratings: list[Name] = Field(default_factory=list, max_length=16)

    @model_validator(mode="after")
    def reachable(self) -> Self:
        if self.gripper and not any(s.approach for s in self.stations.values()):
            raise ValueError("a gripper needs at least one station with an approach")
        return self

    def manifest(self) -> Manifest:
        workable = [name for name, s in self.stations.items() if s.approach is not None]
        skills = [
            self._skill(
                "move_to",
                "Move to a station and stay there. At a station with an approach, stop at the "
                f"approach. {self.travel}",
                list(self.stations),
            )
        ]
        if self.gripper:
            skills += [
                self._skill(
                    "pick",
                    "Open the gripper at the approach, reach into the station, close the gripper "
                    "and back out. Opening drops whatever the arm already holds. The result says "
                    "whether the gripper stopped on something, which does not prove what it holds.",
                    workable,
                ),
                self._skill(
                    "place",
                    "Reach into the station, open the gripper and back out. This does not check "
                    "that the arm held anything.",
                    workable,
                ),
            ]
        return Manifest(
            id=self.id,
            hardware=self.hardware,
            policy=self.policy,
            ratings=self.ratings,
            skills=skills,
        )

    def _skill(self, name: str, description: str, stations: list[str]) -> Skill:
        labels = "; ".join(
            f"{s}: {self.stations[s].label}" for s in stations if self.stations[s].label
        )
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


class Stopped(Exception):
    """The arm was asked to stop, and it was measured to be still."""


@dataclass
class Step:
    doing: str
    station: str
    target: Joints | None = None
    close: bool = False  # Between an approach and its station.
    lost: bool = False  # Starts from an unknown place.
    inside: bool = False  # Ends inside the station.
    grip: float | None = None


@dataclass
class Arm:
    # How close every joint must be to recognise a station, or the path between a station and its
    # approach, in the connector's own units.
    at_station: ClassVar[float]
    on_approach: ClassVar[float]

    settings: StationSettings
    manifest: Manifest
    # Each station's position and approach.
    stations: dict[str, tuple[Joints, Joints | None]] | None = None
    joints: Joints = field(default_factory=dict)  # May include joints that no station names.
    heard: float = -math.inf
    waiting: str | None = None
    busy: bool = False
    # Stations the arm may be in, the one it reaches into, and where it was last left.
    zones: set[str] = field(default_factory=set)
    inside: str | None = None
    lost: bool = False
    parked: Joints | None = None

    def names(self):
        """The joints that place the arm."""
        raise NotImplementedError

    def arrived(self, joint: str) -> float:
        """How close a joint must be to its target."""
        raise NotImplementedError

    def position(self) -> Joints:
        return {j: self.joints[j] for j in self.names()}

    def gaps(self, start: Joints, end: Joints) -> Joints:
        """From one position to another."""
        return {j: end[j] - start[j] for j in self.names()}

    def away(self, other: Joints) -> float:
        """The largest joint difference."""
        return max(map(abs, self.gaps(other, self.joints).values()))

    def shifted(self, before: Joints) -> float:
        """The largest change since an earlier reading, to tell whether the arm moves."""
        return self.away(before)

    def missed(self, target: Joints) -> str | None:
        """The joint that is furthest from a target, if the arm has not arrived there."""
        gaps = {j: abs(gap) for j, gap in self.gaps(target, self.joints).items()}
        over = {j: gap for j, gap in gaps.items() if gap > self.arrived(j)}
        worst = max(over, key=over.get, default=None)
        return worst and f"{worst} is {over[worst]:.3f} from its target"

    def station(self) -> str | None:
        """The station that the arm is at, or at the approach of."""
        for name, positions in self.stations.items():
            if any(p is not None and self.away(p) <= self.at_station for p in positions):
                return name
        return None

    def reaching(self) -> str | None:
        """The station that the arm reaches into, also when it stopped half way."""
        near: dict[str, float] = {}
        for name, (at, approach) in self.stations.items():
            if approach is None or self.away(approach) <= self.at_station < self.away(at):
                continue
            path, here = self.gaps(approach, at), self.gaps(approach, self.joints)
            length = sum(step * step for step in path.values())
            part = sum(here[j] * path[j] for j in path) / length if length else 0
            part = min(1, max(0, part))
            near[name] = self.away({j: approach[j] + part * path[j] for j in path})
        nearest = min(near, key=near.get, default=None)
        return nearest if nearest and near[nearest] <= self.on_approach else None


class StationBackend:
    """Runs the skills. A connector fills in the four methods that raise NotImplementedError."""

    still: ClassVar[float]  # A joint that moves less than this between readings is still.
    _fleet: Fleet

    def __init__(self, arms: list[Arm]):
        if not arms:
            raise ValueError("provide at least one arm")
        self._arms = {arm.settings.id: arm for arm in arms}
        if len(self._arms) != len(arms):
            raise ValueError("every arm needs its own id")

    async def _waiting_for(self, arm: Arm, *, again: bool = False) -> str | None:
        """What the arm lacks. ``again`` checks everything, right before a task."""
        raise NotImplementedError

    async def _listen(self, arm: Arm) -> None:
        """Give newer joint readings a moment to arrive."""
        raise NotImplementedError

    async def _move(self, arm: Arm, step: Step, cancel: asyncio.Event) -> str | None:
        """Move to a position. Return what went wrong, once the arm is measured to be still.

        Raise ``Stopped`` once a cancelled arm is still.
        """
        raise NotImplementedError

    async def _grip(self, arm: Arm, position: float, cancel, data: dict) -> str | None:
        """Move the gripper, and describe it in ``data["gripper"]``. Otherwise like ``_move``."""
        raise NotImplementedError

    async def _tend(self, arm: Arm) -> None:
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

    def _report(self, arm: Arm) -> None:
        if not arm.busy and (arm.parked is None or arm.away(arm.parked) > arm.at_station):
            self._locate(arm)  # Just connected, or moved by somebody else.
        self._fleet.observe(
            arm.settings.id, joints=dict(arm.joints), occupied_zones=sorted(arm.zones)
        )

    def _locate(self, arm: Arm) -> None:
        """Find the arm among its stations. Away from all of them, it may be in any."""
        arm.parked, arm.inside = arm.position(), arm.reaching()
        arm.zones, arm.lost = set(arm.stations), arm.inside is None
        self._settle(arm)

    def _settle(self, arm: Arm) -> None:
        """An arm that stands still at a station holds only that one."""
        if name := arm.station():
            arm.zones, arm.lost = {name, arm.inside or name}, False

    def _steps(self, arm: Arm, skill: str, station: str) -> list[Step]:
        at, approach = arm.stations[station]
        steps = []
        if arm.inside:
            out = arm.stations[arm.inside][1]
            steps.append(Step(f"Backing out of {arm.inside}", arm.inside, out, close=True))
        steps.append(Step(f"Moving to {station}", station, approach or at, lost=arm.lost))
        if skill == "move_to":
            return steps
        reach = Step(f"Reaching into {station}", station, at, close=True, inside=True)
        leave = Step(f"Backing out of {station}", station, approach, close=True)
        gripper = arm.settings.gripper
        opened = Step("Opening the gripper", station, grip=gripper.open)
        closed = Step("Closing the gripper", station, grip=gripper.closed)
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
        # Much can change between two looks at an arm, so check it before every task.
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
                    raise Stopped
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
        except Stopped:
            self._settle(arm)
            return Result(success=False, summary="Stopped on request", data=data)
        finally:
            arm.busy = False
            arm.parked = arm.position()
            data["joints"] = {j: round(v, 4) for j, v in arm.parked.items()}
            self._report(arm)
        return Result(success=True, summary=_summary(skill, station, data), data=data)

    async def _confirm_still(self, arm: Arm, deadline: float | None = None) -> None:
        """Wait until fresh joint readings stop changing. A driver's word is not enough."""
        loop = asyncio.get_running_loop()
        deadline = deadline or loop.time() + STOP_S
        since, before = loop.time(), None
        while loop.time() < deadline:
            if arm.heard > since and (before is None or arm.heard - since >= STILL_S):
                if before is not None and arm.shifted(before) <= self.still:
                    return
                since, before = arm.heard, dict(arm.joints)
            await self._listen(arm)
        raise StopUnconfirmed(f"The joint readings do not show that {arm.settings.id} stopped")


def _summary(skill: str, station: str, data: dict) -> str:
    if skill == "move_to":
        return f"At {station}"
    if skill == "place":
        return f"Opened the gripper at {station} and backed out"
    stalled = data["gripper"]["stalled"]
    found = "stopped on something" if stalled else "closed without meeting anything it could detect"
    return f"Reached into {station}. The gripper {found}"
