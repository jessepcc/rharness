"""Shared workcell controls and goal admission for the virtual parcel relay."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import asdict
from secrets import randbelow
from typing import TYPE_CHECKING

from pydantic import Field

from .contracts import Contract, Task
from .delivery import DeliveryGraph
from .fleet import Run
from .sim import CAMERA, Simulation

if TYPE_CHECKING:
    from .fleet import Fleet

INTERRUPTED = "An arm stopped away from park. Shuffle the scene to recover."


class TargetInput(Contract):
    destination: str


class PadInput(Contract):
    station: str
    blocked: bool


class ShuffleInput(Contract):
    seed: int | None = Field(default=None, ge=0, lt=2**31)


class RelayBackend(Simulation):
    name = "relay"
    width, height = 960, 540
    shared_camera = "overview"
    supports_mcp_control = True

    def __init__(self, *, speed: float = 1, seed: int | None = None):
        super().__init__(speed=speed)
        self.seed = randbelow(2**31) if seed is None else seed
        self._previous_run_id: str | None = None
        self.blocked: set[str] = set()

    def _create_scene(self):
        from .relay_scene import RelayScene

        return RelayScene(self.seed)

    async def _discover(self):
        self._manifest = await self._call(self._scene.manifests)
        self.stations = self._scene.stations
        self.destination = self._scene.destination
        self.blocked = set()
        self._previous_run_id = next(reversed(self._fleet.runs), None)
        self.interrupted = False

    async def _observe(self, robot: str) -> dict:
        self.parcel = await self._call(self._scene.parcel)
        self.interrupted = self._scene.interrupted
        return await super()._observe(robot)

    def _graph(self) -> DeliveryGraph:
        return DeliveryGraph(
            self.stations.values(),
            (
                r.manifest
                for k, r in self._fleet.robots.items()
                if r.online and k not in self._fleet.quarantine
            ),
            self.blocked,
        )

    def telemetry(self) -> dict:
        graph = self._graph()
        at = self.parcel["at"]
        latest = next(reversed(self._fleet.runs), None)
        run = self._fleet.runs.get(latest) if latest != self._previous_run_id else None
        running = run is not None and run.status == "running"
        route, problem = [], None
        if self.interrupted:
            problem = INTERRUPTED
        elif at is not None or not running:
            try:
                route = [asdict(leg) for leg in graph.route(at, self.destination)]
            except ValueError as exc:
                problem = str(exc)
        camera = next(
            (k for k, robot in self._fleet.robots.items() if k in self._manifest and robot.online),
            None,
        )
        return {
            "relay": {
                "seed": self.seed,
                "camera": f"/api/cameras/{camera}/{CAMERA}/stream" if camera else "",
                "parcel": self.parcel,
                "stations": [
                    {
                        **asdict(s),
                        "blocked": s.id in self.blocked,
                        "reachable_by": sorted(graph.reach[s.id]),
                    }
                    for s in self.stations.values()
                ],
                "destination": self.destination,
                "verified": not self._fleet.resetting
                and not self.interrupted
                and at == self.destination
                and (run is None or run.status == "succeeded"),
                "route": route,
                "problem": problem,
                "run_id": run.id if run else None,
            }
        }

    def mcp_world(self, world: dict, *, control: str) -> dict:
        if control == "plan":
            del world["relay"]["route"]
        return world

    def register_mcp_tools(self, fleet: Fleet, add_tool, *, control: str) -> None:
        if control == "plan":
            return

        @add_tool
        async def deliver_parcel(destination: str) -> dict[str, object]:
            """Deliver the single parcel to a station ID from get_world_state. Routes use live reach."""
            fleet.emit("tool", f"deliver_parcel · {destination}")
            run = await self.deliver(destination)
            return {"run_id": run.id, "cursor": fleet.cursor, "status": run.status}

    def install_routes(self, app, fleet: Fleet, controls) -> None:
        @app.post("/api/relay/target")
        async def target(body: TargetInput):
            await self.target(body.destination)
            return self.telemetry()["relay"]

        @app.post("/api/relay/pad")
        async def pad(body: PadInput):
            await self.pad(body.station, body.blocked)
            return self.telemetry()["relay"]

        @app.post("/api/relay/shuffle")
        async def shuffle(body: ShuffleInput):
            await self.shuffle(body.seed)
            return self.telemetry()["relay"]

        @app.post("/api/demo")
        async def demo():
            return (await self.deliver()).view()

    def _require_idle(self):
        if self._fleet.closing:
            raise ValueError("Fleet unavailable during shutdown")
        if (
            self._fleet.resetting
            or self._fleet.resources()[0]
            or any(run.status == "running" for run in self._fleet.runs.values())
        ):
            raise ValueError("Finish the current mission first")

    @contextmanager
    def _editing(self):
        # One event loop owns scene edits. Reject raw MCP and HTTP dispatches too.
        self._require_idle()
        self._fleet.resetting = True
        try:
            yield
        finally:
            self._fleet.resetting = False

    async def shuffle(self, seed: int | None = None):
        with self._editing():
            self.seed = randbelow(2**31) if seed is None else seed
            await self._load()
            self._fleet.change(f"Workcell regenerated · seed {self.seed}")

    async def _update(self, destination: str, blocked: set[str]):
        if destination not in self.stations or destination in blocked:
            raise ValueError("Unknown or blocked destination")
        with self._editing():
            await self._call(self._scene.style, destination, blocked)
            self.destination, self.blocked = destination, blocked
            self._previous_run_id = next(reversed(self._fleet.runs), None)
            await self._capture(next(iter(self._manifest)))
            self._fleet.change(f"Destination · {destination} · blocked {sorted(blocked)}")

    async def target(self, destination: str):
        await self._update(destination, self.blocked)

    async def pad(self, station: str, blocked: bool):
        if len(self._graph().reach.get(station, ())) < 2:
            raise ValueError("Select a shared pad")
        if station in (self.destination, self.parcel["at"]):
            raise ValueError("Cannot block the origin or destination")
        updated = self.blocked | {station} if blocked else self.blocked - {station}
        await self._update(self.destination, updated)

    async def deliver(self, destination: str | None = None) -> Run:
        self._require_idle()
        if self.interrupted:
            raise ValueError(INTERRUPTED)
        if destination is not None and destination != self.destination:
            await self.target(destination)
        plan = self._graph().plan(self.parcel["name"], self.parcel["at"], self.destination)
        return self._fleet.dispatch(plan)

    def validate_plan(self, tasks: list[Task]) -> None:
        """Validate the parcel's complete trajectory in scheduler dependency order."""
        self._require_idle()
        if self.interrupted:
            raise ValueError(INTERRUPTED)
        at = self.parcel["at"]
        if at is None:
            raise ValueError("Parcel is not at a verified station")
        previous = None
        for task in tasks:
            if previous is not None and previous not in task.depends_on:
                raise ValueError(f"{task.id} must depend on the preceding transfer {previous}")
            source, target = task.params.get("source"), task.params.get("target")
            if source != at:
                raise ValueError(f"{task.id} must pick up the parcel at {at}")
            if not isinstance(target, str) or target not in self.stations or target == source:
                raise ValueError(f"{task.id} has an invalid transfer target")
            if at in self.blocked or target in self.blocked:
                raise ValueError(f"{task.id} uses a blocked station")
            at, previous = target, task.id
