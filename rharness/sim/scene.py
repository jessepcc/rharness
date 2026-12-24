"""One MuJoCo world, one plant and the robots on shift. Every call runs on the scene thread."""

from __future__ import annotations

import io
from math import pi

import mujoco as mj
import numpy as np
from PIL import Image

from ..rendering import Renderer, optical_depth
from .plant import VALVES, Incident, Plant, section_x, section_y
from .robots import KINDS, TICK, Robot
from .world import TIMESTEP, build, windsock_quat

CAMERA_SIZE = (480, 360)
VIEW_SIZE = (1280, 720)
_GAS_COLOR = np.array([255.0, 92, 26])


class Scene:
    dt = TIMESTEP

    def __init__(self, incident: Incident, roster: dict[str, str]) -> None:
        self.incident = incident
        self.model = build(incident, roster)
        self.data = mj.MjData(self.model)
        self.plant = Plant(incident)
        self._valve_q = [int(self.model.joint(f"V{v}").qposadr[0]) for v in VALVES]
        closed = -pi / 2 if self._north(incident.open_point) else pi / 2
        self.data.qpos[self._valve_q[incident.open_point - 1]] = closed
        self._sock = int(self.model.body("windsock").mocapid[0])
        mj.mj_forward(self.model, self.data)
        self.robots: dict[str, Robot] = {k: KINDS[kind](self, k) for k, kind in roster.items()}
        # Road columns claimed by robots, and whether each is crossing it right now.
        self.crossings: dict[str, tuple[float, bool]] = {}
        self.seen_valves: dict[int, tuple[str, str]] = {}
        self.readings: list[tuple[str, float]] = []
        self.exposure_s = 0.0
        self.valve_moves = 0
        self._was_open = self.valve_open()
        self._noise = np.random.default_rng(incident.seed + 2)
        self._renderer = Renderer(self.model)
        for _ in range(20):
            self.tick()
        self.reset_score()

    def reset_score(self) -> None:
        """Start the mission clock. The physical state carries on unchanged."""
        self.plant.time = self.plant.released = self.plant.outage_s = 0.0
        self.exposure_s = 0.0
        self.valve_moves = 0

    def score(self) -> dict:
        plant = self.plant
        leaking = self.incident.leak_section
        supplied = plant.supplied()
        return {
            "elapsed_s": round(plant.time, 1),
            "isolated": plant.isolated,
            "isolated_at_s": None if plant.isolated_at is None else round(plant.isolated_at, 1),
            "leak_m3h": round(plant.leak_rate * 3600),
            "released_m3": round(float(plant.released), 2),
            "exposure_s": round(self.exposure_s, 2),
            "outage_s": round(plant.outage_s, 1),
            "valve_moves": self.valve_moves,
            "supplied": supplied,
            "others_supplied": all(ok for s, ok in enumerate(supplied, 1) if s != leaking),
        }

    @staticmethod
    def _north(valve: int) -> bool:
        return valve <= 4

    def tick(self) -> None:
        """Advance 50 ms: robot loops and contact dynamics, then the plant."""
        self.model.opt.wind[:] = self.plant.wind
        for _ in range(round(TICK / TIMESTEP)):
            for robot in self.robots.values():
                robot.control()
            mj.mj_step(self.model, self.data)
        # The port shuts at 0.91 of a quarter turn, so a lever that reads closed also seals.
        self.plant.opening = np.array(
            [max(0.0, 1 - abs(self.valve_angle(v)) / (pi / 2) / 0.91) for v in VALVES]
        )
        self.plant.step(TICK)
        self.data.mocap_quat[self._sock] = windsock_quat(self.plant.wind)
        states = self.valve_open()
        self.valve_moves += sum(a != b for a, b in zip(states, self._was_open, strict=True))
        self._was_open = states
        for robot in self.robots.values():
            if robot.kind == "operator" and robot.exposure() >= 20:
                self.exposure_s += TICK

    # Measurements

    def valve_angle(self, valve: int) -> float:
        return float(self.data.qpos[self._valve_q[valve - 1]])

    def valve_open(self) -> list[bool]:
        return [abs(self.valve_angle(v)) < pi / 4 for v in VALVES]

    def observe_valve(self, valve: int, robot: str) -> str:
        """A robot standing at the valve reads its lever. Nothing else reports it."""
        turned = abs(self.valve_angle(valve)) / (pi / 2)
        state = "open" if turned < 0.08 else "closed" if turned > 0.92 else "partly open"
        self.seen_valves[valve] = (state, robot)
        return state

    def gas(self, point: np.ndarray) -> float:
        """An LEL cell: 0 to 100 percent, with one percent noise."""
        level = float(self.plant.lel(point)[0]) + float(self._noise.normal(0, 0.4))
        return float(np.clip(level, 0, 100))

    def post_reading(self, sensor: str, value: float) -> None:
        self.readings.append((sensor, value))

    def fixed_readings(self) -> dict[str, float]:
        """Sample every installed instrument. The offline detector is simply absent."""
        plant, noise = self.plant, self._noise.normal
        values = {
            "flow_north": plant.feeds[0] * 3600 + noise(0, 4),
            "flow_south": plant.feeds[1] * 3600 + noise(0, 4),
            "wind_toward": (plant.wind_heading + noise(0, 1.5)) % 360,
            "wind_speed": max(0.0, float(np.linalg.norm(plant.wind)) + noise(0, 0.05)),
        }
        points = []
        for section in range(1, 7):
            values[f"flow_{section}"] = plant.draw[section - 1] * 3600 + noise(0, 1)
            values[f"pressure_{section}"] = max(0.0, plant.pressure[section - 1] + noise(0, 0.02))
            points.append((section_x(section), section_y(section), 1.3))
        points += [(-4.2, section_y(1), 1.3), (-4.2, section_y(6), 1.3)]
        names = [f"gas_{s}" for s in range(1, 7)] + ["gas_yard_north", "gas_yard_south"]
        for name, level in zip(names, plant.lel(np.array(points)), strict=True):
            if name != f"gas_{self.incident.offline_detector}":
                values[name] = np.clip(level + noise(0, 0.4), 0, 100)
        return {key: round(float(value), 2) for key, value in values.items()}

    # Cameras

    def _gas_density(self, camera: str, depth: np.ndarray) -> np.ndarray:
        leak, vent = self.plant.leak, self.plant.vent
        parts = [np.concatenate(pair) for pair in zip(leak.view, vent.view, strict=True)]
        return optical_depth(self.model, self.data, camera, depth, *parts)

    def render(self, camera: str, size=CAMERA_SIZE) -> np.ndarray:
        """An ordinary color camera. Methane is invisible to it."""
        return self._renderer.render(self.data, camera, size)

    def jpeg(self, camera: str, size=CAMERA_SIZE) -> bytes:
        return self.encode(self.render(camera, size))

    def spectator(self) -> bytes:
        """The operator's overview with gas painted in. Agents never receive this image."""
        rgb, depth = self._renderer.render(self.data, "overview", VIEW_SIZE, depth=True)
        cover = (1 - np.exp(-22 * self._gas_density("overview", depth)))[..., None] * 0.85
        return self.encode((rgb * (1 - cover) + _GAS_COLOR * cover).astype(np.uint8))

    @staticmethod
    def encode(pixels: np.ndarray, quality: int = 82) -> bytes:
        stream = io.BytesIO()
        Image.fromarray(pixels).save(stream, "JPEG", quality=quality)
        return stream.getvalue()

    def gas_image(self, camera: str) -> tuple[bytes, float]:
        """Optical gas imaging: a gray scene with gas in orange, hidden behind solid objects."""
        rgb, depth = self._renderer.render(self.data, camera, CAMERA_SIZE, depth=True)
        cover = 1 - np.exp(-60 * self._gas_density(camera, depth))
        gray = rgb.mean(-1, keepdims=True) * 0.7
        mixed = gray * (1 - cover[..., None]) + _GAS_COLOR * cover[..., None]
        return self.encode(mixed.astype(np.uint8)), round(float((cover > 0.15).mean() * 100), 1)

    def close(self) -> None:
        self._renderer.close()
