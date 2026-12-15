"""Task-independent image-space skills for the simulated dual X5.

One Fleet job compiles one command chunk. Only the next observation acknowledges
its execution. Object success is deliberately left to RoboDojo's task judge.
"""

import asyncio
from math import pi, sqrt
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from rharness.contracts import Manifest, Plan, Result, Skill, Task

from .motion import Arm

SIDES = ("left", "right")
TABLE = 0.765
POLICIES = ("direct", "centered")


def unproject(u, v, height):
    # Public Gemini 345Lg configuration. USD camera looks along -Z, Y up.
    f = 640 * 10 / 22.212
    s, c = 0.5, sqrt(3) / 2
    dy = (240 - v) / f
    scale = (1.308 - TABLE - height) / (c - s * dy)
    return (u - 320) / f * scale, -0.41 + (s + c * dy) * scale


def refine(image, u, v):
    """Snap a rough point to a small, isolated, similarly colored region."""
    y, x = max(0, v - 32), max(0, u - 32)
    crop = image[y : v + 33, x : u + 33].astype(float)
    seed = np.median(image[max(v - 1, 0) : v + 2, max(u - 1, 0) : u + 2], axis=(0, 1))
    components, _ = label(np.linalg.norm(crop - seed, axis=-1) < 56)
    i = components[v - y, u - x]
    if not i:
        return u, v
    yy, xx = np.where(components == i)
    if not 45 <= len(xx) <= 2000 or np.ptp(xx) >= 48 or np.ptp(yy) >= 48:
        return u, v
    center = x + float(xx.mean()), y + float(yy.mean())
    return center if np.hypot(center[0] - u, center[1] - v) <= 15 else (u, v)


def skills():
    for op in ("tap", "pick", "place", "home"):
        fields = (
            {}
            if op == "home"
            else {
                "u": {"type": "integer", "minimum": 0, "maximum": 639},
                "v": {"type": "integer", "minimum": 0, "maximum": 479},
                "z_mm": {"type": "integer", "minimum": 0, "maximum": 300},
                "yaw_deg": {"type": "number", "minimum": -180, "maximum": 180},
            }
        )
        if op == "tap":
            fields["repeat"] = {"type": "integer", "minimum": 1, "maximum": 12}
        yield Skill(
            name=op,
            description=f"X5 {op}",
            zones=["bench"],
            params_schema={
                "type": "object",
                "properties": fields,
                "additionalProperties": False,
                "required": [k for k in fields if k not in ("yaw_deg", "repeat")],
            },
        )


def as_plan(steps):
    tasks = []
    for i, step in enumerate(steps):
        params = dict(step)
        tasks.append(
            Task(
                id=f"s{i}",
                robot=params.pop("arm"),
                skill=params.pop("op"),
                params=params,
                depends_on=[tasks[-1].id] if tasks else [],
                timeout_s=180.0,
            )
        )
    return Plan(goal="Execute the submitted X5 motion sequence", tasks=tasks)


def joints(obs):
    return {
        side: np.asarray(obs["state"][side + "_arm_joint_state"], dtype=float) for side in SIDES
    }


class Driver:
    """Only one action chunk can own the shared workspace at a time."""

    def __init__(self, urdf: Path, policy: str, obs: dict):
        if policy not in POLICIES:
            raise ValueError("Unknown policy")
        self.arms = {s: Arm(urdf, s) for s in SIDES}
        self.policy = policy
        self.view = obs["vision"]["cam_head"]["color"]
        if self.view.shape != (480, 640, 3):
            raise ValueError("Expected a 640x480 head camera")
        self.held = {}
        self.obs = obs
        self.ready = asyncio.Queue(maxsize=1)
        self.receipt = asyncio.Event()
        self.records = []
        self.generation = 0
        self.pending = None

    async def start(self, fleet):
        self.fleet = fleet
        for side in SIDES:
            fleet.register(
                Manifest(
                    id=side, hardware="simulated ARX X5", policy=self.policy, skills=list(skills())
                )
            )
        self.observe(self.obs)

    async def close(self):
        pass

    def observe(self, obs):
        self.obs = obs
        self.generation += 1
        for side, q in joints(obs).items():
            self.fleet.register(self.fleet.robots[side].manifest)
            self.fleet.observe(side, joints={f"j{i + 1}": float(a) for i, a in enumerate(q)})

    def compile(self, side, op, p):
        arm = self.arms[side]
        q = {
            s: np.clip(a, self.arms[s].lower, self.arms[s].upper)
            for s, a in joints(self.obs).items()
        }
        grip = {s: float(self.obs["state"][s + "_ee_joint_state"][0]) for s in SIDES}
        actions = []

        def add(path, opening):
            grip[side] = opening
            for angles in path:
                q[side] = angles
                actions.append(
                    {
                        **{s + "_arm_joint_state": q[s].tolist() for s in SIDES},
                        **{s + "_ee_joint_state": [grip[s]] for s in SIDES},
                    }
                )

        def dwell(n, opening):
            add([q[side]] * n, opening)

        if op == "home":
            add(arm.home(q[side], speed=0.6), 1.0)
            dwell(5, 1.0)
            return actions, None
        if (op == "place") != (side in self.held):
            raise ValueError("Inconsistent pick/place sequence for arm")
        u, v = p["u"], p["v"]
        if self.policy == "centered":
            u, v = refine(self.view, u, v)
        h = p["z_mm"] / 1000
        x, y = unproject(u, v, h)
        yaw = p.get("yaw_deg", 0) * pi / 180

        def reach(z, opening, speed=0.44):
            add(arm.path(q[side], [x, y, TABLE + z], yaw, speed), opening)

        def clear(z, opening, minimum=0.045, speed=0.44):
            # Near the rim of the workspace an upright wrist can limit Z travel.
            # Only reduce free-space clearance. Never move the contact target.
            while True:
                try:
                    reach(z, opening, speed)
                    return
                except ValueError:
                    if z <= minimum:
                        raise
                    z = max(minimum, z - 0.02)

        if op == "tap":
            top = max(0.078, h + 0.04)
            reach(top, 0.0)
            dwell(4, 0.0)
            down = max(0.027, h - 0.018)
            for _ in range(p.get("repeat", 1)):
                reach(down, 0.0, 0.18)
                dwell(2, 0.0)
                reach(top, 0.0, 0.22)
                dwell(2, 0.0)
        elif op == "pick":
            grasp = max(0.009, h * 0.50)
            clear(h + 0.07, 1.0, h + 0.025)
            reach(grasp, 1.0, 0.20)
            dwell(8, 0.0)
            clear(grasp + 0.135, 0.0, grasp + 0.050, 0.25)
        elif op == "place":
            release = h + self.held[side] + 0.004
            clear(release + 0.07, 0.0, release + 0.025, 0.28)
            reach(release, 0.0, 0.15)
            dwell(9, 1.0)
            clear(release + 0.065, 1.0, release + 0.025)
        else:
            raise ValueError("Unknown skill")
        return actions, [x, y, h]

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        try:
            actions, target = await asyncio.to_thread(self.compile, robot, skill, params)
        except ValueError as e:
            return Result(success=False, summary=str(e))
        if cancel.is_set():
            return Result(success=False, summary="Cancelled before dispatch")
        self.receipt.clear()
        entry = dict(robot=robot, skill=skill, target=target, commands=len(actions))
        self.records.append(entry)
        self.pending = self.generation
        self.ready.put_nowait(actions)
        feedback(0.5, "Awaiting simulator observation")
        await self.receipt.wait()
        actual = joints(self.obs)[robot]
        error = float(np.max(np.abs(actual - actions[-1][robot + "_arm_joint_state"])))
        entry["terminal_joint_error_rad"] = error
        if error < 0.16 and not cancel.is_set():
            if skill == "pick":
                # Remember the commanded grasp depth, not a verified grasp.
                self.held[robot] = max(0.009, target[2] * 0.5)
            elif skill in ("home", "place"):
                self.held.pop(robot, None)
        return Result(success=error < 0.16, summary=f"Final joint error {error:.4f} rad")

    async def next_chunk(self, run):
        if self.pending is not None:
            if self.generation <= self.pending:
                raise ValueError("A fresh observation must follow each chunk")
            self.pending = None
            self.receipt.set()
        while run.status == "running" and self.ready.empty():
            await self.fleet.wait_for_update(self.fleet.revision)
        return None if self.ready.empty() else self.ready.get_nowait()
