"""The simulated fleet as a rharness backend. One worker thread owns physics and rendering."""

from __future__ import annotations

import asyncio
import logging
import os
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from secrets import randbelow
from time import monotonic
from typing import TYPE_CHECKING

from pydantic import Field

from ..contracts import Contract, Feedback, Result

if TYPE_CHECKING:
    from ..fleet import Fleet
    from .scene import Scene

TICK = 0.05
DEFAULT_ROSTER = {"scout": 2, "drone": 1, "operator": 1}
LIMITS = {"scout": 3, "drone": 2, "operator": 2}
HELD_NOTICE_S = 10  # Tell the agent once a robot has been held up this long, in simulated time.


class NewIncident(Contract):
    seed: int | None = Field(default=None, ge=0, lt=2**31)


def parse_roster(text: str) -> dict[str, int]:
    """Read ``scout=2,drone=1,operator=1`` from the command line."""
    roster: dict[str, int] = {}
    for item in text.split(","):
        kind, _, count = item.strip().partition("=")
        if kind not in LIMITS or kind in roster:
            raise ValueError(f"choose robots from {', '.join(LIMITS)}, each named once")
        number = int(count or 1)
        if not 0 < number <= LIMITS[kind]:
            raise ValueError(f"at most {LIMITS[kind]} of {kind}")
        roster[kind] = number
    if sum(n for kind, n in roster.items() if kind != "drone") > 4:
        raise ValueError("the site has docks for four ground robots")
    return roster


@dataclass
class _Call:
    """One running skill, stepped by the scene thread."""

    skill: str
    params: dict
    feedback: Feedback
    cancel: asyncio.Event
    done: asyncio.Future
    steps: object = None
    stopping: int = 0
    reported: bool = False


@dataclass
class _Report:
    """What one batch of ticks produced, handed back to the event loop."""

    robots: dict[str, tuple] = field(default_factory=dict)
    progress: dict[str, tuple[float, str]] = field(default_factory=dict)
    held: dict[str, str] = field(default_factory=dict)
    finished: dict[str, Result | BaseException] = field(default_factory=dict)
    readings: list[tuple[str, float]] = field(default_factory=list)
    entities: list = field(default_factory=list)
    mission: dict = field(default_factory=dict)


class SimBackend:
    name = "sim"

    def __init__(
        self, *, speed: float = 1.0, seed: int | None = None, roster: dict[str, int] | None = None
    ) -> None:
        if not 0.1 <= speed <= 20:
            raise ValueError("speed must be between 0.1 and 20")
        self.speed = speed
        self.seed = randbelow(2**31) if seed is None else seed
        counts = DEFAULT_ROSTER if roster is None else roster
        self.roster = {f"{k}_{i + 1}": k for k, n in counts.items() for i in range(n)}
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="scene")
        self._scene: Scene | None = None
        self._loop_task: asyncio.Task | None = None
        self._calls: dict[str, _Call] = {}
        self._images: dict[tuple[str, str], tuple[float, bytes]] = {}
        self._rendering = asyncio.Lock()
        self._mission: dict = {}
        self._armed = False

    async def _run(self, fn, *args):
        return await asyncio.get_running_loop().run_in_executor(self._worker, fn, *args)

    # Lifecycle

    def _open(self, seed: int) -> None:
        if sys.platform.startswith("linux"):
            os.environ.setdefault("MUJOCO_GL", "egl")
        elif sys.platform == "darwin":
            os.environ.setdefault("MUJOCO_GL", "cgl")
        from .plant import Incident
        from .scene import Scene

        # Free the old GL objects before a new context becomes current.
        self._close_scene()
        self._scene = Scene(Incident.generate(seed), self.roster)

    def _close_scene(self) -> None:
        if self._scene is not None:
            self._scene.close()
            self._scene = None

    async def _load(self, seed: int) -> None:
        from . import incident

        await self._run(self._open, seed)
        self.seed = seed
        self._images.clear()
        self._armed = False
        self._calls_before = self._fleet.tool_calls
        self._fleet.install(incident.site(self._scene.incident, self.speed), namespace=self.name)
        self._publish(await self._run(self._advance, 1, set()), slow=True, baseline=True)

    async def start(self, fleet: Fleet) -> None:
        self._fleet = fleet
        try:
            await self._load(self.seed)
        except BaseException:
            await self.close()
            raise
        self._loop_task = asyncio.create_task(self._loop())

    async def close(self) -> None:
        if self._loop_task:
            self._loop_task.cancel()
            await asyncio.gather(self._loop_task, return_exceptions=True)
        try:
            await self._run(self._close_scene)
        finally:
            self._worker.shutdown()

    # The clock. Everything below ``_advance`` runs on the scene thread.

    async def _loop(self) -> None:
        behind = 0.0
        last, slow_at, view_at = monotonic(), 0.0, 0.0
        try:
            while True:
                if self._fleet.resetting:
                    await asyncio.sleep(0.02)
                    last = monotonic()
                    continue
                if not self._armed and self._fleet.tool_calls > self._calls_before:
                    # Score from the agent's first call, not from when the server started.
                    self._armed = True
                    await self._run(self._scene.reset_score)
                now = monotonic()
                behind = min(behind + (now - last) * self.speed, 0.5 * max(1.0, self.speed))
                last = now
                ticks = min(int(behind / TICK), 12)
                if ticks:
                    behind -= ticks * TICK
                    stops = {r for r, c in self._calls.items() if c.cancel.is_set()}
                    report = await self._run(self._advance, ticks, stops)
                    slow = now - slow_at >= 0.25
                    slow_at = now if slow else slow_at
                    self._publish(report, slow=slow)
                if now - view_at >= 1.5:
                    view_at = now
                    self._fleet.sensors.put_frame("cctv", await self._run(self._cctv))
                await asyncio.sleep(0.01)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            # Robots stop reporting, so the fleet marks them offline and quarantines motion.
            logging.getLogger(__name__).exception("The simulation stopped")
            for call in self._calls.values():
                if not call.done.done():
                    call.done.set_exception(exc)

    def _cctv(self) -> bytes:
        return self._scene.jpeg("overview", (960, 540))

    def _advance(self, ticks: int, stops: set[str]) -> _Report:
        report = _Report()
        for _ in range(ticks):
            for robot, call in list(self._calls.items()):
                if robot not in report.finished:
                    self._step(robot, call, robot in stops, report)
            self._scene.tick()
        for name, robot in self._scene.robots.items():
            report.robots[name] = (robot.pose, robot.joints(), robot.zones())
        report.readings = list(self._scene.fixed_readings().items()) + self._scene.readings
        self._scene.readings = []
        from .incident import entities

        report.entities = entities(self._scene.seen_valves)
        report.mission = self._scene.score()
        return report

    def _step(self, name: str, call: _Call, stop: bool, report: _Report) -> None:
        from .robots import SkillFailure

        robot = self._scene.robots[name]
        try:
            if stop:
                if not call.stopping:
                    if call.steps is not None:
                        call.steps.close()
                    robot.stop()
                call.stopping += 1
                # Report the stop only once the robot is measured standing still.
                if robot.speed < 0.05:
                    report.finished[name] = Result(success=False, summary="Stopped on request")
                return
            if call.steps is None:
                call.steps = robot.skills()[call.skill](**call.params)
            progress, status = next(call.steps)
            if robot.held_by:
                status = f"Waiting for {robot.held_by} to move · {status}"
                if robot.held_s >= HELD_NOTICE_S and not call.reported:
                    call.reported = True
                    report.held[name] = robot.held_by
            report.progress[name] = (progress, status)
        except StopIteration as done:
            outcome = done.value
            report.finished[name] = Result(
                success=True, summary=outcome.summary, data=outcome.data, image=outcome.image
            )
        except SkillFailure as exc:
            robot.stop()
            report.finished[name] = Result(success=False, summary=str(exc))
        except Exception as exc:
            robot.stop()
            report.finished[name] = exc

    def _publish(self, report: _Report, *, slow: bool, baseline: bool = False) -> None:
        from .incident import manifest

        fleet = self._fleet
        for robot, (pose, joints, zones) in report.robots.items():
            if slow:
                fleet.register(manifest(robot, self.roster[robot]))
            fleet.observe(robot, pose=pose, joints=joints, occupied_zones=zones)
        tests = [r for r in report.readings if r[0].startswith("gas_test_")]
        for sensor, value in report.readings if slow else tests:
            fleet.sensors.put(sensor, value)
        # Entities follow readings, so a check never sees a new valve with old pressure.
        fleet.set_entities(report.entities, namespace=self.name, baseline=baseline)
        self._mission = report.mission
        for robot, (progress, status) in report.progress.items():
            if call := self._calls.get(robot):
                call.feedback(progress, status)
        for robot, rival in report.held.items():
            fleet.change(f"{robot} is held up by {rival}, which is standing in its way")
        for robot, result in report.finished.items():
            call = self._calls.pop(robot, None)
            if call is None or call.done.done():
                continue
            if isinstance(result, BaseException):
                call.done.set_exception(result)
            else:
                call.done.set_result(result)

    # Robot and operator interfaces

    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback: Feedback,
        cancel: asyncio.Event,
    ) -> Result:
        if robot not in self.roster or robot in self._calls:
            return Result(success=False, summary="Unknown or busy robot")
        done = asyncio.get_running_loop().create_future()
        self._calls[robot] = _Call(skill, params, feedback, cancel, done)
        return await done

    def validate_plan(self, tasks) -> None:
        from .robots import valve_access

        for task in tasks:
            if task.skill == "operate_valve":
                reach = valve_access(int(task.params["valve"][1:]))
                if task.params["bay"] not in reach:
                    raise ValueError(
                        f"{task.id}: {task.params['valve']} is reached from "
                        f"{' or '.join(reach)}, not {task.params['bay']}"
                    )

    async def _render(self, key: tuple[str, str], max_age_s: float, fn, *args) -> bytes:
        """Render only when someone looks, and share the frame between viewers."""
        async with self._rendering:
            at, jpeg = self._images.get(key, (0.0, b""))
            if monotonic() - at > max_age_s:
                began = monotonic()
                jpeg = await self._run(fn, *args)
                # On a software renderer, leave most of the time to physics.
                spare = 2 * (monotonic() - began)
                self._images[key] = (monotonic() + max(0.0, spare - max_age_s), jpeg)
            return jpeg

    async def capture(self, robot: str, camera: str) -> bytes | None:
        if robot not in self.roster:
            return None
        if camera == "gas":
            return await self._render(
                (robot, camera), 0.2, lambda: self._scene.gas_image(f"{robot}/down")[0]
            )
        return await self._render((robot, camera), 0.2, self._scene.jpeg, f"{robot}/{camera}")

    def telemetry(self) -> dict:
        """Ground truth for the operator console and benchmarks. MCP never exposes it."""
        return {"mission": {"seed": self.seed, "armed": self._armed, **self._mission}}

    async def new_incident(self, seed: int | None = None) -> None:
        fleet = self._fleet
        if fleet.closing or fleet.resetting or fleet.resources()[0]:
            raise ValueError("Finish the current mission first")
        fleet.clear_history()
        fleet.resetting = True
        try:
            await self._load(randbelow(2**31) if seed is None else seed)
        finally:
            fleet.resetting = False
        fleet.change("New incident loaded")

    def install_routes(self, app, fleet, controls) -> None:
        from ..api import mjpeg

        @app.post("/api/sim/incident")
        async def incident(body: NewIncident):
            async with controls:
                await self.new_incident(body.seed)
            return {"seed": self.seed}

        @app.get("/api/sim/view")
        async def view():
            async def frame() -> bytes:
                return await self._render(("", "view"), 0.09, self._scene.spectator)

            return mjpeg(fleet, frame, 0.1)
