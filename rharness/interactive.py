"""One bounded, feedback-producing operation at a time on the apartment workcell."""

from __future__ import annotations

import asyncio
from math import dist
from secrets import randbits

from .contracts import Entity, Manifest, Plan, Skill, Task
from .fleet import Fleet, Run
from .sensors import SensorStore
from .sim import ARM, CAMERA, VACUUM, Simulation

MAX_STEPS = 20
STEP_M = {ARM: 0.02, VACUUM: 0.05}
DESK_X = 3.0
PARK = (4.325, 1.795)
TOLERANCE = 1e-5


def _motion(name: str, description: str, x: tuple, y: tuple, effect: str) -> Skill:
    return Skill(
        name=name,
        description=description,
        params_schema={
            "type": "object",
            "properties": {
                axis: {"type": "number", "minimum": lower, "maximum": upper}
                for axis, (lower, upper) in (("x", x), ("y", y))
            },
            "required": ["x", "y"],
            "additionalProperties": False,
        },
        zones=["desk"],
        effect=effect,
        nominal_duration_s=1.0,
    )


def manifests() -> dict[str, Manifest]:
    return {
        ARM: Manifest(
            id=ARM,
            hardware="MuJoCo",
            policy="SCARA IK",
            cameras=[CAMERA],
            skills=[
                _motion(
                    "move_tool",
                    "Absolute tool XY in metres at travel height. Stay within 0.989 m of base.",
                    (3.10, 4.69),
                    (1.34, 1.82),
                    "move",
                ),
                Skill(
                    name="suction",
                    description="Engage or release suction here. Check attached afterwards.",
                    params_schema={
                        "type": "object",
                        "properties": {"enabled": {"type": "boolean"}},
                        "required": ["enabled"],
                        "additionalProperties": False,
                    },
                    zones=["desk"],
                    effect="grasp",
                    nominal_duration_s=0.5,
                ),
            ],
        ),
        VACUUM: Manifest(
            id=VACUUM,
            hardware="MuJoCo",
            policy="Mobile brush",
            cameras=[CAMERA],
            skills=[
                _motion(
                    "sweep",
                    "Drive toward absolute floor XY in metres with brush on.",
                    (0.25, 4.8),
                    (-1.25, 0.8),
                    "clean",
                )
            ],
        ),
    }


def check_desk(
    *, arm: bool, parked: bool, outside: bool, target_outside: bool, clear: bool
) -> None:
    """Check persistent occupancy, including between runs with no scheduler locks."""
    if arm and not outside:
        raise ValueError("Move vacuum out of the desk zone first")
    if not arm and not target_outside and not parked:
        raise ValueError("Release and park the arm before entering the desk zone")
    if (arm or not outside or not target_outside) and not clear:
        raise ValueError("Desk requires fresh, unoccupied Wi-Fi readings")


def run_summary(run: Run) -> dict:
    """One task per turn. Keep operator-only image URLs and driver exceptions private."""
    job = next(iter(run.jobs.values()))
    return {
        "id": run.id,
        "robot": job.spec.robot,
        "skill": job.spec.skill,
        "params": job.spec.params,
        "status": job.status,
    }


class InteractiveBackend(Simulation):
    name = "interactive"
    console_ui = False
    fail_blocked_jobs = True

    def __init__(self, *, speed: float = 1.0, sensors: SensorStore | None = None) -> None:
        super().__init__(speed=speed)
        self._manifest = manifests()
        self.sensors = sensors or SensorStore([])
        self.readings: dict[str, dict] = {}
        # Tokens are single use and unlikely to collide after a process restart.
        self.revision = randbits(48)
        self._turn = asyncio.Lock()
        self._feedback: dict = {}

    def install_routes(self, app, fleet: Fleet, controls) -> None:
        from .interaction_api import install_ingress

        install_ingress(app, self.sensors)

    def _create_scene(self):
        from .interactive_scene import InteractiveScene

        return InteractiveScene(self.sensors)

    def _workspace_entities(self) -> list[Entity]:
        # Expose only static workspace limits, never ground-truth object poses.
        return [
            Entity(
                id="desk",
                kind="workspace",
                label="Desk workcell",
                zone="desk",
                attributes={"park_xy": list(PARK), "vacuum_outside_at_x_le": DESK_X},
            )
        ]

    async def _observe(self, robot: str) -> dict:
        pose, joints, reading = await self._call(self._scene.readout, robot)
        if robot == ARM:
            occupied = frozenset() if reading.get("parked", False) else frozenset({"desk"})
        else:
            occupied = frozenset() if reading["xy"][0] <= DESK_X else frozenset({"desk"})
        self._fleet.observe(robot, pose=pose, joints=joints, occupied_zones=occupied)
        self._fleet.set_entities(self._workspace_entities(), namespace=self.name)
        if robot in self._active:
            self._feedback = reading.copy()
        self.readings[robot] = reading
        return reading

    async def capture(self, robot: str) -> bytes:
        if robot not in self._manifest:
            raise ValueError("Unknown camera robot")
        await self._capture(robot)
        return self._fleet.snapshot(robot, CAMERA)

    def blocked_zones(self) -> set[str]:
        clear = all(
            s.status == "fresh" and s.occupancy is not None and not s.occupancy.occupied
            for s in self.sensors.observations()
            if s.kind == "wifi_occupancy" and s.zone == "desk"
        )
        return set() if clear else {"desk"}

    def task_zones(self, spec: Task, contract: Skill) -> tuple[str, ...]:
        contract.resolve(spec.params)
        if spec.skill == "sweep":
            x = self.readings.get(VACUUM, {}).get("xy", [0.0])[0]
            if x <= DESK_X and spec.params["x"] <= DESK_X:
                return ()
            return ("desk",)
        return contract.resolve(spec.params)

    def describe_block(self, spec: Task) -> str:
        arm = spec.robot == ARM
        parked = bool(self.readings.get(ARM, {}).get("parked", False))
        outside = self.readings.get(VACUUM, {}).get("xy", [0.0])[0] <= DESK_X
        target_outside = (spec.params.get("x", 0.0) <= DESK_X) if not arm else False
        clear = "desk" not in self.blocked_zones()
        try:
            check_desk(
                arm=arm,
                parked=parked,
                outside=outside,
                target_outside=target_outside,
                clear=clear,
            )
        except ValueError as exc:
            return str(exc)
        return "Required zone is blocked or occupied"

    def check_revision(self, expected_revision: int | None) -> None:
        if expected_revision is None:
            raise ValueError("Revision required")
        if expected_revision != self.revision:
            raise ValueError("Stale revision, observe before acting")

    def on_dispatch(self, tasks: list[Task]) -> None:
        self.revision += 1
        robot = tasks[0].robot
        # A stop can arrive before the worker takes even its first measurement.
        self._feedback = {**self.readings.get(robot, {}), "steps": 0, "reached": False}

    def validate_plan(self, tasks: list[Task]) -> None:
        if len(tasks) != 1 or self._fleet.resources()[0]:
            raise ValueError("Only one action at a time, with no quarantined resources")
        task = tasks[0]
        if task.skill == "move_tool":
            base = self._fleet.robots[task.robot].pose[:2]
            if dist(base, (task.params["x"], task.params["y"])) > 0.989:
                raise ValueError("Target outside the arm workspace")

    def world_view(self, fleet: Fleet) -> dict:
        last = next(reversed(fleet.runs.values()), None)
        return {
            "revision": None if fleet.resources()[0] else self.revision,
            "cursor": fleet.cursor,
            "robots": [
                {**robot.view(), **self.readings[key], "step_m": STEP_M[key]}
                for key, robot in fleet.robots.items()
            ],
            "entities": [e.model_dump() for e in fleet.entities.values()],
            "sensors": [s.model_dump(mode="json") for s in self.sensors.observations()],
            "desk": {"park_xy": list(PARK), "vacuum_outside_at_x_le": DESK_X},
            "max_steps": MAX_STEPS,
            "last_run": run_summary(last) if last else None,
            "locks": fleet.resources()[1],
            "blocked_zones": sorted(fleet.blocked_zones()),
            "quarantine": fleet.quarantine,
        }

    def observation(self) -> dict:
        return self.world_view(self._fleet)

    async def act(self, revision: int, robot: str, skill: str, params: dict) -> dict:
        if self._turn.locked():
            raise ValueError("Action in progress")
        async with self._turn:
            task = Task(id="step", robot=robot, skill=skill, params=params, timeout_s=15)
            run = self._fleet.dispatch(Plan(goal=skill, tasks=[task]), expected_revision=revision)
            job = run.jobs[task.id]
            try:
                # A quarantined driver may outlive its run. Wait for the fleet's
                # terminal decision independently of task cancellation or exit.
                while run.status == "running":
                    await self._fleet.wait_for_update(self._fleet.revision)
            except asyncio.CancelledError:
                self._fleet.cancel(run.id)
                raise
            return {
                "run_id": run.id,
                "task_id": task.id,
                "cursor": self._fleet.cursor,
                "status": job.status,
                "message": "Stop unconfirmed" if robot in self._fleet.quarantine else job.message,
                "feedback": self._feedback,
                "world": self.world_view(self._fleet),
            }
