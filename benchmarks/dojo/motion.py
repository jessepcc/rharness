"""Top-down joint commands for the simulated RoboDojo ARX X5 pair.

All points name the center of the gripping faces in world meters. This is a
kinematic compiler. The caller chooses clear waypoints and coordinates the arms.
"""

from collections.abc import Sequence
from math import atan2, ceil, cos, pi, sin
from pathlib import Path
from typing import Any
from xml.etree import ElementTree

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# RoboDojo env_cfg/robot/dual_x5.yml, env_cfg/arx_x5.yml and robot_config/x5.py.
_BASE_X = {"left": -0.3, "right": 0.3}
_HZ = 25
# XPolicyLab's GPT_6_Astra_Direct_EEF/pose.py reports the X5 gripping face
# along link6 +X at 142.6 to 157.6 mm. Finger motion is transverse to +X.
JAW_OFFSET = 0.1501


def _vector(values: Sequence[Any] | np.ndarray, size: int) -> np.ndarray:
    array = np.asarray(values, dtype=float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f"Expected {size} finite coordinates")
    return array


class Arm:
    """Load the six revolute joints from RoboDojo Assets/Robots/x5/X5A.urdf."""

    def __init__(self, urdf: Path, side: str) -> None:
        if side not in _BASE_X:
            raise ValueError("Expected left or right")
        self.base = np.array([_BASE_X[side], -0.45, 0.765])
        self.mount = Rotation.from_euler("z", pi / 2).as_matrix()
        root = ElementTree.parse(urdf)
        translations, rotations, axes, limits = [], [], [], []
        for i in range(1, 7):
            joint = root.find(f"./joint[@name='joint{i}']")
            if joint is None or joint.get("type") != "revolute":
                raise ValueError(f"Missing revolute joint{i}")
            origin, axis, limit = joint.find("origin"), joint.find("axis"), joint.find("limit")
            if origin is None or axis is None or limit is None:
                raise ValueError(f"Incomplete joint{i}")
            translations.append(_vector(origin.attrib["xyz"].split(), 3))
            rotations.append(_vector(origin.get("rpy", "0 0 0").split(), 3))
            axes.append(_vector(axis.attrib["xyz"].split(), 3))
            limits.append(_vector([limit.attrib[k] for k in ("lower", "upper", "velocity")], 3))
        self.offsets = np.asarray(translations)
        self.rotations = Rotation.from_euler("xyz", rotations).as_matrix()
        self.axes = np.asarray(axes)
        self.lower, self.upper, velocity = np.array(limits).T
        self.velocity = np.minimum(velocity, 5.0)
        if (self.lower >= self.upper).any() or (velocity <= 0).any():
            raise ValueError("Invalid joint limits")

    def _check(self, joints: Sequence[float] | np.ndarray) -> np.ndarray:
        q = _vector(joints, 6)
        if (q < self.lower).any() or (q > self.upper).any():
            raise ValueError("Outside X5 joint limits")
        return q

    def fk(self, joints: Sequence[float] | np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Jaw center and rotation matrix, with approach and jaw axes in columns 0 and 1."""
        q = self._check(joints)
        turns = Rotation.from_rotvec(self.axes * q[:, None]).as_matrix()
        pos, rot = self.base.copy(), self.mount
        for delta, turn in zip(self.offsets, self.rotations @ turns, strict=True):
            pos += rot @ delta
            rot = rot @ turn
        return pos + rot[:, 0] * JAW_OFFSET, rot

    def _ik(self, previous: np.ndarray, xyz: np.ndarray, yaw: float) -> np.ndarray:
        # Seed the elbow-up branch. With the tool pointing down, wrist roll
        # cancels base yaw. Reversing the parallel jaws gives the same grasp.
        x, y, _ = xyz - self.base
        pan = atan2(-x, y)
        roll = previous[5] + (pan - yaw - previous[5] + pi / 2) % pi - pi / 2
        angle = pan - roll
        c, s = cos(angle), sin(angle)
        target = np.array([[0, -c, -s], [0, -s, c], [-1, 0, 0]])
        seed = [pan, pi / 2, pi / 2, -pi / 2, 0, roll]

        def error(q: np.ndarray) -> np.ndarray:
            point, frame = self.fk(q)
            return np.concatenate((point - xyz, JAW_OFFSET * (frame - target).ravel()))

        solution = least_squares(
            error,
            np.clip(seed, self.lower, self.upper),
            bounds=(self.lower, self.upper),
            max_nfev=40,
        )
        if not solution.success or np.linalg.norm(solution.fun) > 1e-4:
            raise ValueError(f"Unreachable X5 jaw target {xyz.tolist()}")
        if np.max(np.abs(solution.x - previous)) > pi:
            raise ValueError("X5 inverse kinematics would change branch")
        return solution.x

    def _time(self, knots: Sequence[np.ndarray] | np.ndarray, speed: float) -> np.ndarray:
        """Resample by simultaneous Cartesian and joint travel time at 25 Hz."""
        if not np.isfinite(speed) or speed < 0.001:
            raise ValueError("Expected speed in m/s, at least 0.001")
        points = np.array([self.fk(q)[0] for q in knots])
        cartesian = np.linalg.norm(np.diff(points, axis=0), axis=1) / speed
        joint = np.max(np.abs(np.diff(knots, axis=0)) / self.velocity, axis=1)
        times = np.r_[0, np.cumsum(np.maximum(cartesian, joint))]
        count = max(1, ceil(times[-1] * _HZ))
        samples = np.linspace(0, times[-1], count + 1)[1:]
        return np.column_stack([np.interp(samples, times, col) for col in np.array(knots).T])

    def home(self, start: Sequence[float] | np.ndarray, speed: float = 0.4) -> np.ndarray:
        """Fold back to the zero-joint reset pose. Invoke from clear space."""
        knots = np.linspace(self._check(start), self._check(np.zeros(6)), 65)
        return self._time(knots, speed)

    def path(
        self,
        start: Sequence[float] | np.ndarray,
        xyz: Sequence[float] | np.ndarray,
        yaw: float = 0.0,
        speed: float = 0.4,
    ) -> np.ndarray:
        """Return N by 6 absolute joint positions in radians, excluding the start.

        Yaw is in radians from world X toward Y along the jaw closing axis.
        Unfold in joint space from home. Once pointing down, follow a straight
        Cartesian segment with the shortest change of jaw orientation.
        """
        q, target = self._check(start), _vector(xyz, 3)
        if not np.isfinite(yaw):
            raise ValueError("Expected a finite yaw")
        point, frame = self.fk(q)
        # Refuse targets outside even a fully extended chain before allocating samples.
        reach = np.linalg.norm(self.offsets, axis=1).sum() + JAW_OFFSET
        if np.linalg.norm(target - self.base) > reach:
            raise ValueError(f"Unreachable X5 jaw target {target.tolist()}")
        if frame[2, 0] > -0.99:
            return self._time(np.linspace(q, self._ik(q, target, yaw), 65), speed)
        heading = atan2(frame[1, 1], frame[0, 1])
        turn = (yaw - heading + pi / 2) % pi - pi / 2
        count = max(1, ceil(np.linalg.norm(target - point) / 0.015), ceil(abs(turn) / 0.15))
        knots = [q]
        for fraction in np.arange(1, count + 1) / count:
            knots.append(
                self._ik(knots[-1], point + fraction * (target - point), heading + fraction * turn)
            )
        if np.max(np.abs(np.diff(knots, axis=0))) > 0.5:
            raise ValueError("Discontinuous X5 trajectory")
        return self._time(knots, speed)
