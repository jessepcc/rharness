"""Servo-controlled SCARA arms, gravity, contacts and a switchable suction constraint."""

from __future__ import annotations

from collections.abc import Iterator
from math import acos, atan2, ceil, cos, dist, pi, sin
from random import Random

import mujoco as mj
import numpy as np

from .cell_model import build_model
from .contracts import Manifest, Skill

PERIOD = 0.05


class Arm:
    def __init__(self, model, data, spec):
        self.id = spec["id"]
        self.base = data.body(self.id).xpos[:2].copy()
        self.links = spec["links"]
        self.park = np.array([*spec["park"], data.site(f"{self.id}_cup").xpos[2]])
        self.elbow = spec["elbow"]
        self.axes = ("shoulder", "elbow", "lift")
        self.q = [int(model.joint(f"{self.id}_{name}").qposadr[0]) for name in self.axes]
        self.u = [model.actuator(f"{self.id}_{name}").id for name in self.axes]
        self.constraint = model.equality(self.id).id
        self.limits = model.jnt_range[self.q][1:]

    def ik(self, xyz) -> np.ndarray:
        x, y = xyz[:2] - self.base
        a, b = self.links
        c = (x * x + y * y - a * a - b * b) / (2 * a * b)
        if abs(c) > 1:
            raise ValueError("Outside arm reach")
        elbow = self.elbow * acos(c)
        shoulder = atan2(y, x) - atan2(b * sin(elbow), a + b * cos(elbow))
        lift = xyz[2] - self.park[2]
        limits = self.limits
        if not (limits[0, 0] <= elbow <= limits[0, 1] and limits[1, 0] <= lift <= limits[1, 1]):
            raise ValueError("Outside joint limits")
        return np.array([shoulder, elbow, lift])

    def reaches(self, xyz) -> bool:
        try:
            self.ik(xyz)
            return True
        except ValueError:
            return False


class RelayScene:
    def __init__(self, seed: int):
        self.seed = seed
        self.model, specs, self.stations = build_model(seed)
        self.data = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.arms = {arm.id: arm for arm in (Arm(self.model, self.data, s) for s in specs)}
        self.size = self.model.geom("box").size.copy()
        self.blocked: set[str] = set()
        self.interrupted = False
        self.tick_steps = round(PERIOD / self.model.opt.timestep)
        self.reach = {}
        for arm in self.arms.values():
            self.data.qpos[arm.q] = self.data.ctrl[arm.u] = arm.ik(arm.park)
            self.reach[arm.id] = [p for p in self.stations if arm.reaches(self.lid_at(p))]
        # Select an endpoint pair without a common handler. No arm gets an assigned role.
        owners = {p: {a for a, points in self.reach.items() if p in points} for p in self.stations}
        pairs = [
            (src, dst)
            for src, group in owners.items()
            for dst, other in owners.items()
            if group and other and group.isdisjoint(other)
        ]
        if not pairs:
            raise ValueError("This cell has no endpoints requiring collaboration")
        source, self.destination = Random(seed).choice(pairs)
        spawn = np.array(self.stations[source].xyz) + [0, 0, self.size[2] + 0.008]
        for axis, value in zip("xyz", spawn, strict=True):
            self.data.joint(f"cargo_{axis}").qpos[0] = value
        self._step(7)
        if self.location() != source:
            raise ValueError("Parcel did not settle on the initial dock")
        self.style(self.destination, set())

    def style(self, destination: str, blocked: set[str]):
        self.blocked = set(blocked)
        self.destination = destination
        for key in self.stations:
            rim = self.model.geom(f"{key}_rim")
            rim.rgba[:] = (0.05, 0.86, 0.58, 1) if key == destination else (0.44, 0.55, 0.6, 1)
            for suffix in range(2):
                self.model.geom(f"{key}_bar{suffix}").rgba[3] = float(key in blocked)

    def manifests(self) -> dict[str, Manifest]:
        manifests = {}
        for key, stations in self.reach.items():
            schema = {
                "type": "object",
                "properties": {
                    name: {"type": "string", "enum": stations} for name in ("source", "target")
                },
                "required": ["source", "target"],
                "additionalProperties": False,
            }
            skill = Skill(
                name="carry",
                effect="relocate",
                nominal_duration_s=5.0,
                preconditions=[
                    "entity_at:parcel:source",
                    "station_unblocked:source",
                    "station_unblocked:target",
                ],
                postconditions=["entity_at:parcel:target", "robot_parked"],
                params_schema=schema,
                zones=["parcel", "workbench"],
                description="Pick the parcel at a reachable source, carry, release and verify it at a reachable target.",
            )
            manifests[key] = Manifest(
                id=key,
                hardware="MuJoCo",
                policy="SCARA · joint servos",
                skills=[skill],
                cameras=["camera_3p"],
            )
        return manifests

    def _step(self, ticks=1):
        mj.mj_step(self.model, self.data, nstep=self.tick_steps * ticks)
        mj.mj_forward(self.model, self.data)

    def observe(self, robot: str):
        arm = self.arms[robot]
        return [*arm.base.tolist(), 0.0], dict(
            zip(arm.axes, self.data.qpos[arm.q].tolist(), strict=True)
        )

    def occupied_zones(self, robot: str):
        arm = self.arms[robot]
        away = dist(self.data.site(f"{arm.id}_cup").xpos, arm.park) > 0.003
        return frozenset({"workbench"}) if away else frozenset()

    def lid_at(self, station):
        return np.array(self.stations[station].xyz) + [0, 0, 2 * self.size[2]]

    def holder(self):
        return next(
            (arm.id for arm in self.arms.values() if self.data.eq_active[arm.constraint]), None
        )

    def location(self) -> str | None:
        """Only a stationary, released, supported parcel can satisfy a goal."""
        if (
            self.holder()
            or np.linalg.norm([self.data.joint(f"cargo_{i}").qvel[0] for i in "xyz"]) > 0.01
        ):
            return None
        xyz = self.data.body("parcel").xpos
        for p, station in self.stations.items():
            surface = self.model.geom(f"{p}_surface")
            delta = np.abs(xyz - station.xyz)
            if (
                np.all(delta[:2] + self.size[:2] <= surface.size[:2])
                and abs(delta[2] - self.size[2]) < 0.002
                and any(
                    set(c.geom) == {surface.id, self.model.geom("box").id}
                    for c in self.data.contact
                )
            ):
                return p
        return None

    def parcel(self) -> dict:
        return {
            "name": "orange parcel",
            "at": self.location(),
            "held_by": self.holder(),
            "xyz": self.data.body("parcel").xpos.tolist(),
        }

    def _move(self, arm: Arm, target, label: str) -> Iterator[float]:
        grasping = self.holder() == arm.id
        start = self.data.qpos[arm.q].copy()
        delta = arm.ik(target) - start
        delta[0] = (delta[0] + pi) % (2 * pi) - pi
        # Cubic time scaling has a peak slope of 1.5. Respect each joint's own speed.
        n = max(1, ceil(1.5 * max(abs(delta) / [2.75, 3.1, 0.52]) / PERIOD))
        for i in range(1, n + 1):
            t = i / n
            self.data.ctrl[arm.u] = start + delta * t * t * (3 - 2 * t)
            self._step()
            if grasping and (self.holder() != arm.id or self._gap(arm) > 0.012):
                raise ValueError("Parcel slipped during transport")
            yield t
        for _ in range(15):
            if dist(self.data.site(f"{arm.id}_cup").xpos, target) < 0.003:
                return
            self._step()
            yield 1.0
        raise ValueError(f"{arm.id} failed to converge during {label}")

    def _gap(self, arm):
        return dist(self.data.site(f"{arm.id}_cup").xpos, self.data.site("lid").xpos)

    def _carry(self, arm, source, target) -> Iterator[tuple[float, str]]:
        def motion(phase, target, label):
            # Seven servo motions, then a final measurement of the released parcel.
            for fraction in self._move(arm, target, label):
                yield (phase + fraction) / 8, label

        pickup = self.data.site("lid").xpos.copy()
        drop = self.lid_at(target)
        approach = (*pickup[:2], arm.park[2])
        above = (*drop[:2], arm.park[2])
        yield from motion(0, approach, "Approaching parcel")
        yield from motion(1, pickup, "Aligning suction cup")
        if self.location() != source or self._gap(arm) > 0.004:
            raise ValueError("Pickup position could not be verified")
        self.data.eq_active[arm.constraint] = True
        yield from motion(2, approach, "Lifting parcel")
        yield from motion(3, above, "Carrying parcel")
        yield from motion(4, drop, "Lowering parcel")
        self.data.eq_active[arm.constraint] = False
        yield from motion(5, above, "Checking release")
        yield from motion(6, arm.park, "Clearing the workbench")
        if self.location() != target:
            raise ValueError("Parcel did not settle on the target")

    def plan(self, robot, skill, params):
        if self.interrupted:
            raise ValueError("An arm stopped away from park. Shuffle the scene to recover.")
        arm = self.arms[robot]
        source, target = params["source"], params["target"]
        if skill != "carry" or source == target or source != self.location():
            raise ValueError("Parcel source has changed or transfer is invalid")
        if not {source, target} <= set(self.reach[robot]) - self.blocked:
            raise ValueError("Transfer is unreachable or blocked")
        goal = self.stations[target].label
        yield from self._carry(arm, source, target)
        yield 1.0, f"Released and verified at {goal}"

    def stop(self, robot):
        arm = self.arms[robot]
        self.data.ctrl[arm.u] = self.data.qpos[arm.q]
        self.data.eq_active[arm.constraint] = False
        self._step(14)
        # Never admit a second arm over a tool stranded above a shared station.
        self.interrupted = any(
            dist(self.data.site(f"{a.id}_cup").xpos, a.park) > 0.003 for a in self.arms.values()
        )
