"""Two virtual S1 servers over a shared headless MuJoCo scene."""

from __future__ import annotations

import asyncio
import io
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from time import monotonic

from PIL import Image

from .contracts import Feedback, Manifest, Mode, Result, Skill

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
            )
        ],
    ),
}


class SimBackend:
    name = "sim"

    def __init__(self, *, speed: float = 1.0) -> None:
        if not 0.1 <= speed <= 50:
            raise ValueError("speed must be between 0.1 and 50")
        self.speed = speed
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="scene")
        self._pulse: asyncio.Task | None = None
        self._manifest = dict(MANIFESTS)
        self._active: set[str] = set()
        self._faults: set[str] = set()
        self._frames: dict[str, bytes] = {}
        self._last_render: dict[str, float] = {}
        self._capture_lock = asyncio.Lock()
        self.samples: list[dict] = []
        self.recording = False

    async def _call(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self._worker, fn, *args)

    def _open(self) -> None:
        # The GL context, scene mutation and rendering all belong to one thread.
        if sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        import mujoco

        from .scene import Scene

        self._scene = Scene()
        self._renderer = mujoco.Renderer(self._scene.model, height=320, width=512)

    async def camera_calibration(self, robot: str) -> tuple[list[float], list[float], float]:
        return await self._call(self._scene.camera_calibration, robot)

    def _jpeg(self, robot: str) -> bytes:
        self._renderer.update_scene(self._scene.data, camera=robot)
        stream = io.BytesIO()
        Image.fromarray(self._renderer.render()).save(stream, "JPEG", quality=86)
        return stream.getvalue()

    async def _capture(self, robot: str) -> None:
        async with self._capture_lock:
            jpeg = await self._call(self._jpeg, robot)
            self._frames[robot] = jpeg
            self._last_render[robot] = monotonic()
            self._fleet.frame(robot, CAMERA, jpeg)

    async def _observe(self, robot: str) -> dict:
        pose, joints = await self._call(self._scene.observe, robot)
        self._fleet.observe(robot, pose=pose, joints=joints)
        return {"pose": pose, "joints": joints}

    async def start(self, fleet) -> None:
        self._fleet = fleet
        try:
            await self._call(self._open)
            for robot, manifest in self._manifest.items():
                fleet.register(manifest)
                await self._observe(robot)
                await self._capture(robot)
        except BaseException:
            await self.close()
            raise
        self._pulse = asyncio.create_task(self._sensors())

    async def _sensors(self) -> None:
        last_beat = 0.0
        while True:
            if monotonic() - last_beat >= 0.5:
                for robot, manifest in self._manifest.items():
                    self._fleet.register(manifest)
                    if robot not in self._active:
                        await self._observe(robot)
                        self._fleet.frame(robot, CAMERA, self._frames[robot])
                last_beat = monotonic()
            for robot in tuple(self._active):
                if monotonic() - self._last_render[robot] >= 0.12:
                    await self._capture(robot)
            await asyncio.sleep(0.03)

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
            self._manifest[ARM] = MANIFESTS[ARM]
        else:
            self._manifest[ARM] = MANIFESTS[ARM].model_copy(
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
        await self._capture(ARM)
        self._fleet.change("Leader input applied")

    def fault(self, robot: str) -> None:
        if robot not in self._active:
            raise ValueError("a running simulated action is required")
        self._faults.add(robot)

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
            steps = await self._call(self._scene.plan, robot, skill, params)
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
                feedback(*step)
                await self._observe(robot)
                target += 0.05 / self.speed
                await asyncio.sleep(max(0, target - monotonic()))
            await self._observe(robot)
            await self._capture(robot)
            message = (
                "Block positions verified"
                if robot == ARM
                else f"{params['room']} coverage verified"
            )
            return Result(success=True, summary=message)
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
        if hasattr(self, "_renderer"):
            await self._call(self._renderer.close)
        self._worker.shutdown()
