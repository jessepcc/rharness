"""System 1 for the simulated fleet: local control loops that move real actuators.

Each skill is a generator stepped once per 50 ms control tick. It yields ``(progress, status)``
and returns an :class:`Outcome`. Raise :class:`SkillFailure` for a controlled failure. No skill
here knows about the leak, the other robots' findings or the mission: that is the agent's job.
"""

from __future__ import annotations

from collections.abc import Callable, Iterator
from dataclasses import dataclass, field
from math import acos, atan2, cos, hypot, pi, sin
from typing import TYPE_CHECKING

import numpy as np

from .plant import PITCH, ROW_Y, SECTIONS, TRIP_LEL, VALVES, section_x, section_y, valve_xy
from .world import DOCK_X, LEVER_Z

if TYPE_CHECKING:
    from .scene import Scene

TICK = 0.05
ROAD_Y = 2.6  # Beyond this a ground robot is inside a bay or yard.
CRUISE_Z = 5.5
YARDS = {"yard_north": 1, "yard_south": -1}

Steps = Iterator[tuple[float, str]]


class SkillFailure(ValueError):
    """The skill ended safely without achieving its effect."""


@dataclass
class Outcome:
    summary: str
    data: dict = field(default_factory=dict)
    image: bytes | None = None


def _wrap(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


def bay_of(x: float, y: float) -> str | None:
    """Ground zone containing a point, or None on the road and at the docks."""
    if abs(y) < ROAD_Y or x < -1.5 * PITCH:
        return None
    side = 1 if y > 0 else -1
    if x < -PITCH / 2:
        return "yard_north" if side > 0 else "yard_south"
    column = min(int((x + PITCH / 2) // PITCH), 2)
    return f"bay_{column + 1 if side > 0 else 6 - column}"


def valve_access(valve: int) -> dict[str, float]:
    """Ground zones from which a valve lever can be reached, with the standing x position."""
    x, y = valve_xy(valve)
    candidates = {bay_of(x + dx, y): x + dx for dx in (-0.55, 0.55)}
    return {zone: at for zone, at in candidates.items() if zone}


class Robot:
    kind = ""
    held_by: str | None = None  # The robot in our way, and for how long it has been there.
    held_s = 0.0

    def __init__(self, scene: Scene, name: str) -> None:
        self.scene, self.name = scene, name
        model = scene.model
        joint = model.joint(f"{name}/root")
        self._q, self._v = int(joint.qposadr[0]), int(joint.dofadr[0])

    def actuator(self, name: str) -> int:
        return self.scene.model.actuator(f"{self.name}/{name}").id

    @property
    def xyz(self) -> np.ndarray:
        return self.scene.data.qpos[self._q : self._q + 3]

    @property
    def yaw(self) -> float:
        w, x, y, z = self.scene.data.qpos[self._q + 3 : self._q + 7]
        return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    @property
    def speed(self) -> float:
        return float(np.linalg.norm(self.scene.data.qvel[self._v : self._v + 3]))

    @property
    def pose(self) -> list[float]:
        return [round(float(v), 3) for v in (*self.xyz[:2], self.yaw)]

    def zones(self) -> list[str]:
        zone = bay_of(*self.xyz[:2])
        return [zone] if zone else []

    def joints(self) -> dict[str, float]:
        return {}

    def skills(self) -> dict[str, Callable[..., Steps]]:
        raise NotImplementedError

    def control(self) -> None:
        """Run once per physics step, for loops too fast for the 20 Hz tick."""

    def stop(self) -> None:
        """Command a halt in place. The caller waits for measured motion to end."""


class GroundRobot(Robot):
    """Differential drive with lane keeping and local give-way behaviour."""

    radius, track, top_speed = 0.16, 0.28, 1.6

    def __init__(self, scene: Scene, name: str) -> None:
        super().__init__(scene, name)
        self.dock = tuple(float(v) for v in self.xyz[:2])
        self._wheels = (self.actuator("wheel_l"), self.actuator("wheel_r"))

    def drive(self, forward: float, turn: float) -> None:
        for wheel, sign in zip(self._wheels, (-1, 1), strict=True):
            self.scene.data.ctrl[wheel] = (forward + sign * turn * self.track) / self.radius

    def stop(self) -> None:
        self.drive(0, 0)
        self.scene.crossings.pop(self.name, None)
        self._clear()

    def _hold(self, rival: str) -> None:
        self.held_by = rival
        self.held_s += TICK
        if self.held_s > 60:
            raise SkillFailure(f"Path blocked by {rival}")

    def _clear(self) -> None:
        self.held_by, self.held_s = None, 0.0

    def face(self, heading: float) -> Iterator[None]:
        for _ in range(160):
            error = _wrap(heading - self.yaw)
            if abs(error) < 0.025:
                break
            self.drive(0, float(np.clip(3.5 * error, -2.0, 2.0)))
            yield
        self.drive(0, 0)
        yield

    def _others(self) -> Iterator[GroundRobot]:
        for other in self.scene.robots.values():
            if other is not self and isinstance(other, GroundRobot):
                yield other

    def _obstruction(self, remaining: float) -> str | None:
        """A robot just ahead, or a road column that another robot is crossing."""
        look = min(1.05, remaining)
        here = float(self.xyz[0])
        x, y = here + look * cos(self.yaw), self.xyz[1] + look * sin(self.yaw)
        for other in self._others():
            if hypot(other.xyz[0] - x, other.xyz[1] - y) < 0.8:
                return other.name
        # Stop short of a column in use. Braking from full speed takes about 0.3 m.
        x = here + min(1.4, remaining) * cos(self.yaw)
        for name, (column, crossing) in self.scene.crossings.items():
            if name != self.name and crossing and abs(y) < ROAD_Y:
                if abs(x - column) < 1 and 0.6 < abs(here - column) > abs(x - column):
                    return name
        return None

    def _wait_for(self, rival: Callable[[], str | None]) -> Iterator[None]:
        while name := rival():
            self.drive(0, 0)
            self._hold(name)
            yield
        self._clear()

    def _cross(self, x: float, y: float, *, lane: bool) -> Iterator[None]:
        """Cross the road at one column. Nobody else may claim, enter or stand in it meanwhile."""
        crossings = self.scene.crossings
        start = float(self.xyz[1])
        # A robot stopped on the road goes first: whoever claimed the column is waiting for it.
        leaving = not lane and abs(start) < ROAD_Y
        low, high = min(start, y) - 0.9, max(start, y) + 0.9

        def claimed() -> str | None:
            for name, (column, crossing) in crossings.items():
                if name != self.name and abs(column - x) < 1.5 and (crossing or not leaving):
                    return name
            return None

        def occupied() -> str | None:
            for other in self._others():
                near = 1.5 if other.speed > 0.1 else 0.85
                across = float(other.xyz[1])
                if abs(other.xyz[0] - x) < near and abs(across) < ROAD_Y:
                    if not leaving or low < across < high:
                        return other.name
            return None

        yield from self._wait_for(claimed)
        crossings[self.name] = (x, False)
        if lane:
            yield from self.drive_to(x, self.dock[1])
        yield from self._wait_for(occupied)
        crossings[self.name] = (x, True)
        yield from self.drive_to(x, y)
        del crossings[self.name]

    def drive_to(self, x: float, y: float, *, slow: float = 1.0) -> Iterator[None]:
        here = self.xyz
        if hypot(x - here[0], y - here[1]) < 0.06:
            return
        yield from self.face(atan2(y - here[1], x - here[0]))
        for _ in range(1600):
            here = self.xyz
            dx, dy = x - here[0], y - here[1]
            along = dx * cos(self.yaw) + dy * sin(self.yaw)
            if along < 0.03:
                break
            error = _wrap(atan2(dy, dx) - self.yaw) if along > 0.25 else 0.0
            if blocker := self._obstruction(along):
                # Keep turning toward the waypoint, so a skewed heading cannot hold two robots.
                self.drive(0, float(np.clip(3.0 * error, -1.5, 1.5)))
                self._hold(blocker)
                yield
                continue
            self._clear()
            pace = min(self.top_speed * slow, 1.8 * along + 0.06)
            self.drive(pace * max(0.0, cos(error)), 3.0 * error)
            yield
        else:
            raise SkillFailure("Could not reach the waypoint")
        self.drive(0, 0)
        yield

    def pull_over(self) -> Iterator[None]:
        """Leave a bay straight back onto our own lane and stop between the crossing columns."""
        x, y = (float(v) for v in self.xyz[:2])
        if abs(y - self.dock[1]) > 0.25:
            yield from self._cross(x, self.dock[1], lane=False)
        yield from self.drive_to(max(round(x / PITCH) * PITCH, DOCK_X), self.dock[1])

    def travel(self, x: float, y: float) -> Iterator[None]:
        """Along our own lane, then across the road into the bay."""
        yield from self.pull_over()
        yield from self._cross(x, y, lane=True)

    def _home(self) -> Steps:
        for _ in self.pull_over():
            yield 0.2, "Leaving the bay"
        for _ in self.drive_to(*self.dock):
            yield 0.6, "Returning to dock"
        for _ in self.face(0):
            yield 0.95, "Docking"
        return Outcome("Docked", {"pose": self.pose})


class Scout(GroundRobot):
    """Certified for explosive atmospheres. Measures gas along a bay's pipework."""

    kind = "scout"

    def sniff(self) -> float:
        point = self.scene.data.site(f"{self.name}/sniffer").xpos
        return self.scene.gas(point)

    def skills(self):
        return {"inspect_bay": self._inspect, "return_home": self._home}

    def _inspect(self, bay: str) -> Steps:
        section = int(bay[-1])
        side = 1 if section <= 3 else -1
        # Keep the pipe on the robot's left, where the sniffer and mast camera point.
        start = section_x(section) - side * 1.95
        finish = section_x(section) + side * 1.95
        y = side * (ROW_Y - 1.1)
        for _ in self.travel(start, y):
            yield 0.1, f"Driving to {bay}"
        for _ in self.face(0 if side > 0 else pi):
            yield 0.3, "Aligning with the pipe"
        samples: list[tuple[float, float]] = []
        photo, peak = self.scene.jpeg(f"{self.name}/mast"), -1.0
        motion = self.drive_to(finish, y, slow=0.4)
        bins: dict[int, list[float]] = {}
        for tick, _ in enumerate(motion):
            level = self.sniff()
            x = float(self.scene.data.site(f"{self.name}/sniffer").xpos[0])
            samples.append((x, level))
            bins.setdefault(round(x / 0.5), []).append(level)
            if level > peak + 5 and tick % 4 == 0:
                photo, peak = self.scene.jpeg(f"{self.name}/mast"), level
            progress = 0.3 + 0.6 * abs(x - start) / (2 * 1.95)
            yield min(progress, 0.9), f"Sampling the pipework · {level:.0f}% LEL"
        highest_x, highest = max(samples, key=lambda s: s[1])
        self.scene.post_reading(f"gas_test_{section}", round(highest, 1))
        valves = {}
        for valve in VALVES:
            if bay in valve_access(valve):
                valves[f"V{valve}"] = self.scene.observe_valve(valve, self.name)
        for _ in self.pull_over():
            yield 0.95, "Clearing the bay"
        profile = [
            {"x": round(k * 0.5, 1), "lel_pct": round(sum(v) / len(v), 1)}
            for k, v in sorted(bins.items())
        ]
        return Outcome(
            f"Highest gas in {bay}: {highest:.0f}% LEL at x={highest_x:.1f} m",
            {"bay": bay, "max_lel_pct": round(highest, 1), "profile": profile, "valves": valves},
            photo,
        )


class Operator(GroundRobot):
    """Mobile manipulator. Not certified for explosive atmospheres."""

    kind = "operator"
    radius, track, top_speed = 0.18, 0.33, 1.4
    LINK = 0.72
    MOUNT_X, SHOULDER_Z, TOOL = 0.2, 0.18 + 0.3 + 0.34, 0.25
    STOW = {"yaw": 0.0, "shoulder": -2.2, "elbow": 2.5, "wrist": 1.0, "roll": 0.0}
    GRIP_R = 0.3

    def __init__(self, scene: Scene, name: str) -> None:
        super().__init__(scene, name)
        model = scene.model
        self._arm = {j: self.actuator(j) for j in self.STOW}
        self._angle = {j: int(model.joint(f"{name}/{j}").qposadr[0]) for j in self.STOW}
        for joint, value in self.STOW.items():
            scene.data.qpos[self._angle[joint]] = value
            scene.data.ctrl[self._arm[joint]] = value
        self._stance = (*self.dock, 0.0)

    def joints(self) -> dict[str, float]:
        return {j: round(float(self.scene.data.qpos[a]), 3) for j, a in self._angle.items()}

    @property
    def tip(self) -> np.ndarray:
        return self.scene.data.site(f"{self.name}/tip").xpos

    def exposure(self) -> float:
        """The onboard monitor samples the arm and the chassis, whichever is worse."""
        chassis = self.scene.data.site(f"{self.name}/monitor").xpos
        return max(self.scene.gas(self.tip), self.scene.gas(chassis))

    def skills(self):
        return {"operate_valve": self._operate, "return_home": self._home}

    def stop(self) -> None:
        super().stop()
        for joint, actuator in self._arm.items():
            self.scene.data.ctrl[actuator] = self.scene.data.qpos[self._angle[joint]]

    def _brace(self) -> None:
        """Hold the base against the lever's reaction torque."""
        x, y, heading = self._stance
        along = (x - self.xyz[0]) * cos(self.yaw) + (y - self.xyz[1]) * sin(self.yaw)
        self.drive(6 * along, 14 * _wrap(heading - self.yaw))

    def _reach(self, target: np.ndarray, lever: float) -> None:
        """Aim the tool straight down at a world point, prongs either side of the lever."""
        self._brace()
        yaw = self.yaw
        dx, dy = target[0] - self.xyz[0], target[1] - self.xyz[1]
        ahead = dx * cos(yaw) + dy * sin(yaw) - self.MOUNT_X
        left = -dx * sin(yaw) + dy * cos(yaw)
        turret = atan2(left, ahead)
        r, h = hypot(ahead, left), target[2] + self.TOOL - self.SHOULDER_Z
        reach = min(hypot(r, h), 2 * self.LINK - 0.01)
        lift = atan2(h, r) + acos(reach / (2 * self.LINK))
        bend = -acos(np.clip(reach**2 / (2 * self.LINK**2) - 1, -1, 1))
        # The two-pronged tool repeats every half turn. Stay on the branch nearest the last
        # command, so it never spins around while engaged.
        held = self.scene.data.ctrl[self._arm["roll"]]
        roll = held + (yaw + turret - lever - held + pi / 2) % pi - pi / 2
        goal = (turret, -lift, -bend, pi / 2 + lift + bend, roll)
        for joint, value in zip(("yaw", "shoulder", "elbow", "wrist", "roll"), goal, strict=True):
            self.scene.data.ctrl[self._arm[joint]] = value

    def _glide(self, target: np.ndarray, lever: float, pace: float = 0.5) -> Iterator[None]:
        start = self.tip.copy()
        steps = max(4, int(np.linalg.norm(target - start) / pace / TICK))
        for k in range(1, steps + 1):
            blend = k / steps
            self._reach(start + (target - start) * blend * blend * (3 - 2 * blend), lever)
            yield
        for _ in range(8):
            self._reach(target, lever)
            yield

    def _fold(self) -> Iterator[None]:
        start = {j: self.scene.data.ctrl[a] for j, a in self._arm.items()}
        for k in range(1, 25):
            blend = (k / 24) ** 2 * (3 - 2 * k / 24)
            for joint, actuator in self._arm.items():
                value = start[joint] + (self.STOW[joint] - start[joint]) * blend
                self.scene.data.ctrl[actuator] = value
            yield

    def _guard(self, motion: Iterator[None], progress: float, status: str) -> Steps:
        """Trip on the onboard gas monitor, back out and report. This needs no network."""
        for _ in motion:
            level = self.exposure()
            if level >= TRIP_LEL:
                self.stop()
                for _ in self._fold():
                    yield progress, "Gas alarm, stowing the arm"
                for _ in self.pull_over():
                    yield progress, "Gas alarm, withdrawing"
                raise SkillFailure(f"Onboard monitor read {level:.0f}% LEL. Withdrew to the road")
            yield progress, status

    def _operate(self, valve: str, position: str, bay: str) -> Steps:
        number = int(valve[1:])
        vx, vy = valve_xy(number)
        side = 1 if vy > 0 else -1
        stand = valve_access(number)[bay]
        yield from self._guard(self.travel(stand, side * (ROW_Y - 0.95)), 0.2, f"Driving to {bay}")
        yield from self._guard(self.face(side * pi / 2), 0.4, f"Facing {valve}")
        self._stance = (*self.xyz[:2], self.yaw)
        before = self.scene.valve_angle(number)
        goal = 0.0 if position == "open" else -side * pi / 2

        def at(angle: float, lift: float) -> np.ndarray:
            return np.array(
                [vx + self.GRIP_R * cos(angle), vy + self.GRIP_R * sin(angle), LEVER_Z + lift]
            )

        yield from self._guard(self._glide(at(before, 0.22), before), 0.5, f"Reaching {valve}")
        yield from self._guard(
            self._glide(at(before, -0.05), before, 0.25), 0.55, f"Engaging {valve}"
        )

        def swing() -> Iterator[None]:
            # Push slightly past the stop so the lever, not the tool, sets the final angle.
            reach_past = 0.2 if goal > before else -0.2
            final = goal + reach_past if abs(goal - before) > 0.1 else before
            steps = max(1, int(abs(final - before) / 0.04))
            for k in range(1, steps + 1):
                angle = before + (final - before) * k / steps
                self._reach(at(angle, -0.05), angle)
                yield
            for _ in range(8):
                self._reach(at(final, -0.05), final)
                yield

        yield from self._guard(swing(), 0.7, f"Turning {valve}")
        after = self.scene.valve_angle(number)
        yield from self._guard(self._glide(at(after, 0.22), after), 0.8, "Releasing the lever")
        yield from self._guard(self._fold(), 0.85, "Stowing the arm")
        measured = self.scene.observe_valve(number, self.name)
        yield from self._guard(self.pull_over(), 0.95, "Clearing the bay")
        if measured != position:
            raise SkillFailure(f"{valve} measured {measured}, expected {position}")
        return Outcome(
            f"{valve} measured {measured}",
            {"valve": valve, "position": measured, "turned_deg": round(abs(after - before) * 57.3)},
        )


class Drone(Robot):
    """Quadrotor with a downward color and optical gas imaging camera."""

    kind = "drone"
    MASS = 2.4

    def __init__(self, scene: Scene, name: str) -> None:
        super().__init__(scene, name)
        self.pad = self.xyz.copy()
        self._rotors = [self.actuator(f"r{k}") for k in range(4)]
        self._goal = self.pad.copy()
        self._drift = np.zeros(3)  # Goal velocity, fed forward to the position loop.
        self._bias = np.zeros(3)
        self.flying = False
        # Rotor layout: r0 (+,+), r1 (-,+), r2 (-,-), r3 (+,-), arm 0.3 m, yaw torque 0.02 m.
        layout = np.array(
            [[1, 1, 1, 1], [0.3, 0.3, -0.3, -0.3], [-0.3, 0.3, 0.3, -0.3], [-0.02, 0.02] * 2]
        )
        self._mix = np.linalg.inv(layout)

    def zones(self) -> list[str]:
        x, y, z = self.xyz
        zone = bay_of(x, y) if z > 1 else None
        return [zone.replace("bay", "air")] if zone and zone.startswith("bay") else []

    def skills(self):
        return {"survey": self._survey, "return_home": self._home}

    def stop(self) -> None:
        if self.flying:
            self._goal, self._drift = self.xyz.copy(), np.zeros(3)

    def control(self) -> None:
        data = self.scene.data
        if not self.flying:
            data.ctrl[self._rotors] = 0
            return
        velocity = data.qvel[self._v : self._v + 3]
        rates = data.qvel[self._v + 3 : self._v + 6]
        error = np.clip(self._goal - self.xyz, -2.5, 2.5)
        self._bias = np.clip(self._bias + error * 1.2 * self.scene.dt, -2, 2)
        wanted = 3.2 * error + self._bias + 3.0 * (self._drift - velocity)
        wanted[:2] = np.clip(wanted[:2], -4, 4)
        wanted[2] = np.clip(wanted[2], -4, 5) + 9.81
        w, x, y, z = data.qpos[self._q + 3 : self._q + 7]
        roll = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = float(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
        yaw = self.yaw
        ahead = wanted[0] * cos(yaw) + wanted[1] * sin(yaw)
        left = -wanted[0] * sin(yaw) + wanted[1] * cos(yaw)
        tilt = np.array([-left / 9.81 - roll, ahead / 9.81 - pitch, _wrap(-yaw) * 0.3])
        torque = np.array([3.6, 3.6, 1.2]) * tilt - np.array([0.62, 0.62, 0.7]) * rates
        thrust = self.MASS * wanted[2] / max(0.6, cos(roll) * cos(pitch))
        data.ctrl[self._rotors] = np.clip(self._mix @ np.array([thrust, *torque]), 0, 14)

    def fly_to(self, target: np.ndarray, tolerance: float = 0.15) -> Iterator[None]:
        self.flying = True
        start = self.xyz.copy()
        distance = float(np.linalg.norm(target - start))
        travel = max(1.2, distance / 2.4)
        for k in range(1, 900):
            blend = min(1.0, k * TICK / travel)
            self._goal = start + (target - start) * blend * blend * (3 - 2 * blend)
            self._drift = (target - start) * 6 * blend * (1 - blend) / travel
            if blend == 1 and np.linalg.norm(self.xyz - target) < tolerance and self.speed < 0.25:
                return
            yield
        raise SkillFailure("Could not hold position in the wind")

    def _climb(self) -> Iterator[None]:
        if self.xyz[2] < CRUISE_Z - 0.5:
            yield from self.fly_to(np.array([*self.xyz[:2], CRUISE_Z]), 0.4)

    def _survey(self, area: str) -> Steps:
        section = int(area[-1])
        for _ in self._climb():
            yield 0.2, "Climbing"
        goal = np.array([section_x(section), section_y(section), CRUISE_Z])
        for _ in self.fly_to(goal):
            yield 0.5, f"Flying to {area}"
        for _ in range(10):
            yield 0.8, "Imaging"
        image, coverage = self.scene.gas_image(f"{self.name}/down")
        height = float(self.xyz[2]) - 0.9
        width = 2 * height * 0.554 * 4 / 3  # tan(58 deg / 2), 4:3 image, at pipe height
        return Outcome(
            f"Gas imaging of {area}: plume covers {coverage:.1f}% of the frame",
            {
                "area": area,
                "plume_frame_pct": coverage,
                "image_center_xy": [round(float(v), 2) for v in self.xyz[:2]],
                "image_width_m": round(width, 2),
                "image_up": "north (+y)",
            },
            image,
        )

    def _home(self) -> Steps:
        for _ in self._climb():
            yield 0.2, "Climbing"
        for _ in self.fly_to(np.array([*self.pad[:2], CRUISE_Z]), 0.12):
            yield 0.6, "Returning to pad"
        for _ in self.fly_to(np.array([*self.pad[:2], 0.32]), 0.1):
            yield 0.9, "Landing"
        self.flying = False
        for _ in range(12):
            yield 0.97, "Landing"
        return Outcome("Landed", {"pose": self.pose})


KINDS: dict[str, type[Robot]] = {"scout": Scout, "operator": Operator, "drone": Drone}
__all__ = ["DOCK_X", "KINDS", "SECTIONS", "Outcome", "Robot", "SkillFailure"]
