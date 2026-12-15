"""Bounded kinematic actions on the existing apartment, owned by the scene thread."""

from collections.abc import Iterator
from math import atan2, ceil, dist

import numpy as np

from .interactive import DESK_X, MAX_STEPS, PARK, STEP_M, TOLERANCE, check_desk
from .scene import ARM, TRAVEL_HEIGHT, VACUUM, ZONE_ROWS, Scene
from .sensors import SensorStore


def waypoint(start, target, step, count):
    """Linear interpolation. The motion proof runs this expression on symbolic reals."""
    return start + (target - start) * (step / count)


class InteractiveScene(Scene):
    def __init__(self, sensors: SensorStore) -> None:
        super().__init__()
        self.sensors = sensors
        self.steps = {ARM: 0, VACUUM: 0}
        self.reached = {ARM: False, VACUUM: False}

    def _xy(self, robot: str) -> np.ndarray:
        if robot == ARM:
            return self.data.site("tool_tip").xpos[:2].copy()
        return self.data.body("vacuum_base").xpos[:2].copy()

    def _parked(self) -> bool:
        return self._held is None and dist(self._xy(ARM), PARK) <= TOLERANCE

    def readout(self, robot: str) -> tuple[list, dict, dict]:
        pose, joints = self.observe(robot)
        reading = {
            "xy": self._xy(robot).tolist(),
            "steps": self.steps[robot],
            "reached": self.reached[robot],
        }
        if robot == ARM:
            reading.update(attached=self._held is not None, parked=self._parked())
        return pose, joints, reading

    def _check(self, robot: str, target_x: float) -> None:
        clear = all(
            s.status == "fresh" and s.occupancy is not None and not s.occupancy.occupied
            for s in self.sensors.observations()
            if s.kind == "wifi_occupancy" and s.zone == "desk"
        )
        check_desk(
            arm=robot == ARM,
            parked=self._parked(),
            outside=self._xy(VACUUM)[0] <= DESK_X,
            target_outside=target_x <= DESK_X,
            clear=clear,
        )

    def stop(self, robot: str) -> None:
        # Freeze in place, including a held block. Never auto-release on interruption.
        if robot == VACUUM:
            self._indicator(VACUUM, False)

    def plan(self, robot: str, skill: str, params: dict) -> Iterator[tuple[float, str]]:
        self.steps[robot] = 0
        self.reached[robot] = False
        return self._steps(robot, skill, params)

    def _steps(self, robot: str, skill: str, params: dict) -> Iterator[tuple[float, str]]:
        if skill == "suction":
            self._check(robot, self._xy(ARM)[0])
            self.leader(0, 0, params["enabled"])
            self.steps[robot] = 1
            self.reached[robot] = (self._held is not None) == params["enabled"]
            if not self.reached[robot]:
                raise ValueError("Suction state did not match request")
            yield 1.0, "Suction state confirmed"
            return

        start = self._xy(robot)
        target = np.array([params["x"], params["y"]], dtype=float)
        delta = target - start
        count = max(1, ceil(dist(start, target) / STEP_M[robot]))
        limit = min(count, MAX_STEPS)
        for step in range(1, limit + 1):
            self._check(robot, target[0])
            xy = waypoint(start, target, step, count)
            if robot == ARM:
                self._set_tool((*xy, TRAVEL_HEIGHT))
            else:
                previous = self._xy(VACUUM)
                self._drive(xy, atan2(delta[1], delta[0]))
                self._indicator(VACUUM, step != limit)
                for room in ZONE_ROWS:
                    self._clean_segment(previous, xy, room, np.empty((0, 2)), np.empty(0, bool))
            self.steps[robot] = step
            self.reached[robot] = dist(self._xy(robot), target) <= TOLERANCE
            yield step / limit, "Target reached" if self.reached[robot] else "Partial motion"
