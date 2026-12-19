"""Two virtual S1 servers over a shared headless MuJoCo scene."""

from __future__ import annotations

import asyncio
import io
import os
import sys
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from time import monotonic
from typing import TYPE_CHECKING

from PIL import Image
from pydantic import Field

from .contracts import Contract, Feedback, Manifest, Mode, Result, Skill, Task

if TYPE_CHECKING:
    from .scene import Scene


class ModeInput(Contract):
    mode: Mode


class RecordInput(Contract):
    enabled: bool


class LeaderInput(Contract):
    dx: float = Field(default=0, ge=-0.05, le=0.05)
    dy: float = Field(default=0, ge=-0.05, le=0.05)
    grip: bool | None = None


@dataclass(frozen=True)
class Policy:
    """An in-process S1 replacement. The iterator runs on the scene thread."""

    manifest: Manifest
    plan: Callable[[Scene, str, dict], Iterator[tuple[float, str]]]


ARM, VACUUM = "arm_01", "vacuum_01"
CAMERA = "camera_3p"
MANIFESTS = {
    ARM: Manifest(
        id=ARM,
        policy="SCARA · IK",
        hardware="MuJoCo",
        cameras=[CAMERA],
        skills=[
            Skill(
                name="sort_blocks",
                description="Sort the three blocks onto color-matched pads and verify placement.",
                params_schema={"type": "object", "additionalProperties": False},
                zones=["desk"],
                effect="sort",
                nominal_duration_s=13.0,
                preconditions=["zone_clear:desk"],
                postconditions=["blocks_sorted:desk", "robot_parked"],
            )
        ],
    ),
    VACUUM: Manifest(
        id=VACUUM,
        policy="Raster coverage",
        hardware="MuJoCo",
        cameras=[CAMERA],
        skills=[
            Skill(
                name="vacuum_room",
                description="Clean one floor zone and check for remaining debris.",
                params_schema={
                    "type": "object",
                    "properties": {"room": {"type": "string", "enum": ["living_room", "desk"]}},
                    "required": ["room"],
                    "additionalProperties": False,
                },
                zones=[],
                zone_param="room",
                effect="clean",
                nominal_duration_s=10.0,
                preconditions=["zone_clear:room"],
                postconditions=["debris_cleared:room"],
            )
        ],
    ),
}


class Simulation:
    """One physics thread owns the scene and GL context for all skill servers."""

    width, height = 512, 320
    shared_camera: str | None = None

    def __init__(self, *, speed: float = 1.0) -> None:
        if not 0.1 <= speed <= 50:
            raise ValueError("speed must be between 0.1 and 50")
        self.speed = speed
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="scene")
        self._renderer = None
        self._pulse: asyncio.Task | None = None
        self._policies: dict[str, Policy] = {}
        self._manifest: dict[str, Manifest] = {}
        self._active: set[str] = set()
        self._faults: set[str] = set()
        self._frames: dict[str, bytes] = {}
        self._last_render: dict[str, float] = {}
        self._capture_lock = asyncio.Lock()

    async def _call(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self._worker, fn, *args)

    def _open(self) -> None:
        # The GL context, scene mutation and rendering all belong to one thread.
        if sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        elif sys.platform == "darwin":
            os.environ.setdefault("MUJOCO_GL", "cgl")
        from .rendering import create_renderer

        scene = self._create_scene()
        # Renderer construction makes a new context current. Free the old GL objects
        # first, or their IDs can refer to the replacement's offscreen framebuffer.
        self._close_renderer()
        self._renderer = create_renderer(scene.model, height=self.height, width=self.width)
        self._scene = scene

    def _close_renderer(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    def _jpeg(self, robot: str) -> bytes:
        self._renderer.update_scene(self._scene.data, camera=self.shared_camera or robot)
        stream = io.BytesIO()
        Image.fromarray(self._renderer.render()).save(stream, "JPEG", quality=86)
        return stream.getvalue()

    async def _capture(self, robot: str) -> None:
        async with self._capture_lock:
            jpeg = await self._call(self._jpeg, robot)
            for key in self._manifest if self.shared_camera else (robot,):
                self._frames[key] = jpeg
                self._last_render[key] = monotonic()
                self._fleet.frame(key, CAMERA, jpeg)

    def _read(self, robot: str):
        """Run on the scene thread. Scenes may also report occupancy and world objects."""
        pose, joints = self._scene.observe(robot)
        occupancy = getattr(self._scene, "occupied_zones", None)
        objects = getattr(self._scene, "entities", None)
        return (
            pose,
            joints,
            occupancy(robot) if occupancy else None,
            objects() if objects else None,
        )

    async def _observe(self, robot: str) -> dict:
        pose, joints, zones, entities = await self._call(self._read, robot)
        self._fleet.observe(robot, pose=pose, joints=joints, occupied_zones=zones)
        if entities is not None:
            self._fleet.set_entities(entities, namespace=getattr(self, "name", "sim"))
        return {"pose": pose, "joints": joints}

    async def _discover(self) -> None:
        """Scenes with geometry-dependent capabilities may refresh their manifests."""

    async def _load(self) -> None:
        await self._call(self._open)
        await self._discover()
        for robot, manifest in self._manifest.items():
            self._fleet.register(manifest)
            await self._observe(robot)
        for robot in self._manifest:
            await self._capture(robot)
            if self.shared_camera:
                break

    async def start(self, fleet) -> None:
        self._fleet = fleet
        try:
            await self._load()
        except BaseException:
            await self.close()
            raise
        self._pulse = asyncio.create_task(self._sensors())

    async def _sensors(self) -> None:
        last_beat = 0.0
        while True:
            if getattr(self._fleet, "resetting", False):
                await asyncio.sleep(0.03)
                continue
            if monotonic() - last_beat >= 0.5:
                for robot, manifest in self._manifest.items():
                    self._fleet.register(manifest)
                    if robot not in self._active:
                        await self._observe(robot)
                        self._fleet.frame(robot, CAMERA, self._frames[robot])
                last_beat = monotonic()
            for robot in self._manifest:
                if self._active and monotonic() - self._last_render[robot] >= 0.12:
                    await self._capture(robot)
            await asyncio.sleep(0.03)

    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback: Feedback,
        cancel: asyncio.Event,
    ) -> Result:
        if robot not in self._manifest or robot in self._active:
            return Result(success=False, summary="Unknown or busy robot")
        self._manifest[robot].skill(skill).resolve(params)
        self._active.add(robot)
        try:
            if policy := self._policies.get(robot):
                steps = await self._call(policy.plan, self._scene, skill, params)
            else:
                steps = await self._call(self._scene.plan, robot, skill, params)
            last_step = None
            start = target = monotonic()
            while True:
                if cancel.is_set():
                    raise ValueError("Stopped")
                if robot in self._faults:
                    raise ValueError("Simulated skill failure")
                if monotonic() - start >= timeout_s:
                    raise ValueError("Simulation deadline exceeded")
                if self._manifest[robot].mode == "teleop":
                    feedback(0, "Paused for leader teleoperation")
                    await asyncio.sleep(0.05)
                    target = monotonic()
                    continue
                step = await self._call(next, steps, None)
                if step is None:
                    break
                last_step = step
                feedback(*step)
                await self._observe(robot)
                target += 0.05 / self.speed
                await asyncio.sleep(max(0, target - monotonic()))
            await self._observe(robot)
            await self._capture(robot)
            if not last_step or last_step[0] != 1.0:
                raise ValueError("Policy ended without a verified completion step")
            return Result(success=True, summary=last_step[1])
        except ValueError as exc:
            await self._call(self._scene.stop, robot)
            await self._observe(robot)
            await self._capture(robot)
            return Result(success=False, summary=str(exc))
        finally:
            self._active.discard(robot)
            self._faults.discard(robot)

    async def close(self) -> None:
        if self._pulse:
            self._pulse.cancel()
            await asyncio.gather(self._pulse, return_exceptions=True)
        try:
            if self._renderer is not None:
                await self._call(self._close_renderer)
        finally:
            self._worker.shutdown()


class SimBackend(Simulation):
    name = "sim"

    def __init__(self, *, speed: float = 1.0, policies: tuple[Policy, ...] = ()) -> None:
        super().__init__(speed=speed)
        self._policies = {p.manifest.id: p for p in policies}
        if len(self._policies) != len(policies) or self._policies.keys() - MANIFESTS.keys():
            raise ValueError("provide at most one policy per simulated robot")
        self._autonomous = dict(MANIFESTS)
        for robot, policy in self._policies.items():
            manifest = policy.manifest
            if (
                manifest.mode != "autonomous"
                or manifest.cameras != [CAMERA]
                or manifest.hardware != "MuJoCo"
            ):
                raise ValueError("policy must describe an autonomous MuJoCo robot with camera_3p")
            if robot == ARM and any("desk" not in skill.zones for skill in manifest.skills):
                raise ValueError("arm skills must reserve the desk")
            self._autonomous[robot] = manifest
        self._manifest = dict(self._autonomous)
        self.samples: list[dict] = []
        self.recording = False

    def _create_scene(self):
        from .scene import Scene

        return Scene()

    async def camera_calibration(self, robot: str) -> tuple[list[float], list[float], float]:
        return await self._call(self._scene.camera_calibration, robot)

    async def reset(self) -> None:
        if self._active or self._manifest[ARM].mode == "teleop":
            raise ValueError("cannot reset during motion or takeover")
        await self._call(self._scene.reset)
        for robot in self._manifest:
            await self._observe(robot)
            await self._capture(robot)
        self._fleet.change("Virtual apartment reset")

    def mode(self, mode: Mode) -> None:
        if mode == "autonomous":
            self.record(False)
            self._manifest[ARM] = self._autonomous[ARM]
        else:
            self._manifest[ARM] = self._autonomous[ARM].model_copy(
                update={"mode": mode, "policy": "Leader teleop · virtual"}
            )
        self._fleet.register(self._manifest[ARM])

    def record(self, enabled: bool) -> None:
        if enabled and self._manifest[ARM].mode != "teleop":
            raise ValueError("take manual control first")
        if enabled and not self.recording:
            self.samples.clear()
            self._started_at = monotonic()
        self.recording = enabled

    async def leader(self, dx: float, dy: float, grip: bool | None) -> None:
        if self._manifest[ARM].mode != "teleop":
            raise ValueError("take manual control first")
        await self._call(self._scene.leader, dx, dy, grip)
        sample = await self._observe(ARM)
        if self.recording:
            self.samples.append(
                {"t": monotonic() - self._started_at, "dx": dx, "dy": dy, "grip": grip, **sample}
            )
            if len(self.samples) >= 10000:
                self.recording = False
        for robot in self._manifest:
            await self._capture(robot)
        self._fleet.change("Leader input applied")

    def validate_plan(self, tasks: list[Task]) -> None:
        for task in tasks:
            manifest = self._manifest.get(task.robot)
            if manifest is None or manifest.mode != "autonomous":
                raise ValueError(f"{task.robot} unavailable for autonomous execution")

    def fault(self, robot: str) -> None:
        if robot not in self._active:
            raise ValueError("a running simulated action is required")
        self._faults.add(robot)

    def install_routes(self, app, fleet, controls) -> None:
        from fastapi import HTTPException
        from fastapi.responses import JSONResponse

        def simulation(robot: str) -> SimBackend:
            if robot != ARM:
                raise HTTPException(404, "Only available for the simulated arm")
            if robot in fleet.quarantine:
                raise ValueError("Arm is quarantined")
            return self

        def update_recording() -> None:
            r = fleet.robots[ARM]
            r.recording, r.samples = self.recording, len(self.samples)
            fleet.changed()

        @app.post("/api/sim/reset")
        async def reset_scene():
            if controls.locked() or any(r.status == "running" for r in fleet.runs.values()):
                raise ValueError("Finish the current mission first")
            async with controls:
                if fleet.resources()[0]:
                    raise ValueError("Cannot reset an occupied scene")
                fleet.resetting = True
                try:
                    await self.reset()
                finally:
                    fleet.resetting = False
            return {"status": "reset"}

        @app.post("/api/robots/{robot}/mode")
        async def mode(robot: str, body: ModeInput):
            async with controls:
                sim = simulation(robot)
                if fleet.resources()[1].get("desk") not in (None, robot):
                    raise ValueError("Desk occupied by another robot")
                sim.mode(body.mode)
                update_recording()
                fleet.emit("mode", f"{robot} · {body.mode}", wake=True)
                return {"mode": body.mode}

        @app.post("/api/robots/{robot}/leader")
        async def leader(robot: str, body: LeaderInput):
            async with controls:
                sim = simulation(robot)
                await sim.leader(body.dx, body.dy, body.grip)
                update_recording()
                return {"samples": len(sim.samples)}

        @app.post("/api/robots/{robot}/record")
        async def record(robot: str, body: RecordInput):
            async with controls:
                sim = simulation(robot)
                sim.record(body.enabled)
                update_recording()
                return {"recording": sim.recording}

        @app.get("/api/robots/{robot}/recording")
        async def recording(robot: str):
            return JSONResponse(
                {"robot": robot, "samples": simulation(robot).samples},
                headers={"Content-Disposition": 'attachment; filename="demonstration.json"'},
            )

        @app.post("/api/robots/{robot}/fault")
        async def fault(robot: str):
            simulation(robot).fault(robot)
            fleet.emit("safety", f"Fault injected · {robot}", wake=True)
            return {"robot": robot}
