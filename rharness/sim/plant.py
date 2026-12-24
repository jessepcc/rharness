"""The process side of the simulated site: a gas ring main, its leak, and the plume.

Plain NumPy with no MuJoCo and no robots, so the physics can be tested on its own. The ring
has six sections in a loop, split by seven hand valves and fed from one header:

    header -V1- L1 -V2- L2 -V3- L3 -V4- L4 -V5- L5 -V6- L6 -V7- header

One valve is always left closed (the "open point"), so the ring runs as two radial legs.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import cos, pi, radians, sin

import numpy as np

SECTIONS = range(1, 7)
VALVES = range(1, 8)
PITCH = 5.0  # Bay width along the road, metres.
ROW_Y = 5.0  # The pipe runs at y = +5 (north) and y = -5 (south).
PIPE_Z = 0.9
FEED_BAR = 4.0
MIN_BAR = 3.0  # A consumer below this pressure is out of service.
LEL = 0.05  # Lower explosive limit of methane, volume fraction.
ENTRY_LEL = 10.0  # Percent LEL below which an unrated robot may enter.
TRIP_LEL = 20.0  # Percent LEL that counts as an exposure for an unrated robot.

_VOLUME = 0.2  # Normal m3 stored per bar in one section.
_CONDUCTANCE = 4.0  # Normal m3/s per bar through one open valve.
_PUFF_S = 0.1
_REACH = 26.0  # Drop puffs that have left the site.
_LEAK = 0.05  # Normal m3/s at full pressure, 180 m3/h.
CONSUMERS = ("boiler", "furnace", "dryer", "kiln", "turbine", "laboratory")


def section_x(section: int) -> float:
    return (section - 1) * PITCH if section <= 3 else (6 - section) * PITCH


def section_y(section: int) -> float:
    return ROW_Y if section <= 3 else -ROW_Y


def valve_xy(valve: int) -> tuple[float, float]:
    """V1 to V3 sit west of their section on the north row. V4 is on the east crossing."""
    if valve <= 3:
        return section_x(valve) - PITCH / 2, ROW_Y
    if valve == 4:
        return section_x(3) + PITCH / 2, ROW_Y
    return section_x(valve - 1) - PITCH / 2, -ROW_Y


def valve_sections(valve: int) -> tuple[int, int]:
    """Neighbouring sections, with 0 for the supply header."""
    return valve - 1, valve % 7


@dataclass(frozen=True)
class Incident:
    """Everything hidden from the agent about one seeded site."""

    seed: int
    leak_section: int
    leak_offset: float
    open_point: int
    wind_deg: float  # Direction the wind blows toward, counter-clockwise from east.
    wind_mps: float
    vent_section: int
    vent_rate: float  # Normal m3/s.
    offline_detector: int
    demand: tuple[float, ...]

    @classmethod
    def generate(cls, seed: int) -> Incident:
        rng = np.random.default_rng(seed)
        # (leaking section, open point, wind blows east). The supply reaches every section
        # from the west, so gas blowing west hides the upstream valve. Sections 3 and 4
        # still have a clean valve one bay further upstream; nearer ones would not.
        cases = [(s, v, True) for v in (3, 4, 5) for s in SECTIONS if v not in (s, s + 1)]
        cases += [(3, 5, False), (4, 3, False)] * 2
        leak, open_point, eastward = cases[int(rng.integers(len(cases)))]
        # The wind also drifts away from the road, so the plume follows the pipe row.
        tilt = (1 if leak <= 3 else -1) * float(rng.uniform(0, 6))
        # Close to the pipe, the permitted vent looks just like a leak: methane is methane. Keep it
        # clear of the bays an operator must stand in, so every incident has a safe solution.
        row = (leak <= 3) if not eastward else None
        vents = [s for s in SECTIONS if abs(s - leak) > 1 and (s <= 3) != row]
        if open_point == 4 and leak not in (3, 4):
            vents = [s for s in vents if s != 3]
        vent = int(rng.choice(vents))
        offline = int(rng.choice([s for s in SECTIONS if s != vent]))
        return cls(
            seed=seed,
            leak_section=leak,
            leak_offset=float(rng.uniform(-1.4, 1.4)),
            open_point=open_point,
            wind_deg=tilt if eastward else 180 - tilt,
            wind_mps=float(rng.uniform(2.0, 2.8)),
            vent_section=vent,
            vent_rate=float(rng.uniform(0.015, 0.025)),
            offline_detector=offline,
            demand=tuple(float(v) for v in rng.uniform(0.03, 0.08, 6)),
        )

    @property
    def leak_xyz(self) -> np.ndarray:
        s = self.leak_section
        return np.array([section_x(s) + self.leak_offset, section_y(s), PIPE_Z])

    @property
    def vent_xyz(self) -> np.ndarray:
        s = self.vent_section
        return np.array([section_x(s) + 0.3, section_y(s) * 1.07, 1.1])


@dataclass
class _Plume:
    """Gaussian puffs carried by the wind. They keep drifting after the source stops."""

    source: np.ndarray
    clock: float = 0.0
    position: np.ndarray = field(default_factory=lambda: np.empty((0, 3)))
    mass: np.ndarray = field(default_factory=lambda: np.empty(0))
    travel: np.ndarray = field(default_factory=lambda: np.empty(0))

    @property
    def sigma(self) -> np.ndarray:
        return 0.15 + 0.1 * self.travel

    @property
    def view(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        return self.position, self.sigma, self.mass

    def step(self, dt: float, rate: float, wind: np.ndarray, burst: float = 1.0) -> None:
        self.position = self.position + wind * dt
        self.travel = self.travel + float(np.linalg.norm(wind)) * dt
        keep = self.travel < _REACH
        if not keep.all():
            self.position, self.mass = self.position[keep], self.mass[keep]
            self.travel = self.travel[keep]
        self.clock += dt
        while self.clock >= _PUFF_S:
            self.clock -= _PUFF_S
            if rate > 1e-5:
                self.position = np.vstack((self.position, self.source))
                self.mass = np.append(self.mass, rate * _PUFF_S * burst)
                self.travel = np.append(self.travel, 0.0)

    def fraction(self, points: np.ndarray) -> np.ndarray:
        """Volume fraction at each point, with the ground reflecting the plume."""
        if not len(self.mass):
            return np.zeros(len(points))
        delta = points[:, None, :] - self.position[None]
        flat = (delta[..., :2] ** 2).sum(-1)
        up = delta[..., 2] ** 2
        down = (points[:, None, 2] + self.position[None, :, 2]) ** 2
        spread = 2 * self.sigma**2
        peak = self.mass / ((2 * pi) ** 1.5 * self.sigma**3)
        return (
            peak * np.exp(-flat / spread) * (np.exp(-up / spread) + np.exp(-down / spread))
        ).sum(-1)


class Plant:
    """Pressures, flows and gas. Valve openings come from the MuJoCo valve joints."""

    def __init__(self, incident: Incident) -> None:
        self.incident = incident
        self.time = 0.0
        self.opening = np.ones(7)
        self.opening[incident.open_point - 1] = 0.0
        self.pressure = np.full(6, FEED_BAR)
        self.leak = _Plume(incident.leak_xyz)
        self.vent = _Plume(incident.vent_xyz)
        self.leak_rate = 0.0
        self.released = 0.0  # Normal m3 from the leak.
        self.isolated_at: float | None = None
        self.outage_s = 0.0  # Consumer-seconds lost by consumers off the leaking section.
        self._rng = np.random.default_rng(incident.seed + 1)
        self._gust = np.zeros(2)
        for _ in range(400):
            self.step(0.05)
        self.time = self.released = self.outage_s = 0.0
        self.isolated_at = None

    @property
    def wind(self) -> np.ndarray:
        angle = radians(self.wind_heading)
        speed = self.incident.wind_mps * (1 + self._gust[1])
        return np.array([speed * cos(angle), speed * sin(angle), 0.0])

    @property
    def wind_heading(self) -> float:
        return self.incident.wind_deg + self._gust[0]

    def step(self, dt: float) -> None:
        # Slow, bounded meander. The gust state is an Ornstein-Uhlenbeck process.
        self._gust += -self._gust * dt / 6 + self._rng.normal(0, (1.6, 0.04)) * dt**0.5
        self._flow_step(dt)
        # Turbulent bursts average to the leak rate.
        self.leak.step(dt, self.leak_rate, self.wind, self._rng.uniform(0.4, 1.6))
        self.vent.step(dt, self.incident.vent_rate, self.wind)
        self.time += dt
        self.released += self.leak_rate * dt
        leaking = self.incident.leak_section - 1
        for index, pressure in enumerate(self.pressure):
            if index != leaking and pressure < MIN_BAR:
                self.outage_s += dt
        if self.isolated_at is None and self.isolated:
            self.isolated_at = self.time
        elif not self.isolated:
            self.isolated_at = None

    def _flow_step(self, dt: float) -> None:
        """Implicit Euler on the linear network. Stable for any valve opening."""
        matrix = np.eye(6) * _VOLUME / dt
        rhs = self.pressure * _VOLUME / dt
        for valve in VALVES:
            g = _CONDUCTANCE * self.opening[valve - 1]
            a, b = valve_sections(valve)
            for here, there in ((a, b), (b, a)):
                if here:
                    matrix[here - 1, here - 1] += g
                    if there:
                        matrix[here - 1, there - 1] -= g
                    else:
                        rhs[here - 1] += g * FEED_BAR
        for index, demand in enumerate(self.incident.demand):
            if self.pressure[index] >= MIN_BAR:
                rhs[index] -= demand
            else:
                matrix[index, index] += demand / MIN_BAR
        leaking = self.incident.leak_section - 1
        matrix[leaking, leaking] += _LEAK / FEED_BAR
        self.pressure = np.clip(np.linalg.solve(matrix, rhs), 0, FEED_BAR)
        self.leak_rate = _LEAK * self.pressure[leaking] / FEED_BAR

    @property
    def draw(self) -> np.ndarray:
        """Flow actually taken by each consumer, normal m3/s."""
        demand = np.array(self.incident.demand)
        return np.where(self.pressure >= MIN_BAR, demand, demand * self.pressure / MIN_BAR)

    @property
    def feeds(self) -> tuple[float, float]:
        """Flow leaving the header into the north (V1) and south (V7) legs."""
        north = _CONDUCTANCE * self.opening[0] * (FEED_BAR - self.pressure[0])
        south = _CONDUCTANCE * self.opening[6] * (FEED_BAR - self.pressure[5])
        return float(north), float(south)

    @property
    def isolated(self) -> bool:
        """True when no open path links the leaking section to the header."""
        reached, frontier = {0}, [0]
        while frontier:
            here = frontier.pop()
            for valve in VALVES:
                if self.opening[valve - 1] > 0.05 and here in (pair := valve_sections(valve)):
                    there = pair[1] if pair[0] == here else pair[0]
                    if there not in reached:
                        reached.add(there)
                        frontier.append(there)
        return self.incident.leak_section not in reached

    def lel(self, points: np.ndarray) -> np.ndarray:
        """Percent of the lower explosive limit at each point."""
        points = np.atleast_2d(points)
        return (self.leak.fraction(points) + self.vent.fraction(points)) / LEL * 100

    def supplied(self) -> list[bool]:
        return [bool(p >= MIN_BAR) for p in self.pressure]
