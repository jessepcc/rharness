"""Shared workcell controls and goal admission for the virtual parcel relay."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import asdict
from secrets import randbelow

from .delivery import DeliveryGraph
from .fleet import Run
from .sim import CAMERA, Simulation

INTERRUPTED = "An arm stopped away from park. Shuffle the scene to recover."


class RelayBackend(Simulation):
    name = "relay"
    width, height = 960, 540
    shared_camera = "overview"

    def __init__(self, *, speed: float = 1, seed: int | None = None):
        super().__init__(speed=speed)
        self.seed = randbelow(2**31) if seed is None else seed
        self.run_id: str | None = None
        self.blocked: set[str] = set()

    def _create_scene(self):
        from .relay_scene import RelayScene

        return RelayScene(self.seed)

    async def _discover(self):
        self._manifest = await self._call(self._scene.manifests)
        self.stations = self._scene.stations
        self.destination = self._scene.destination
        self.blocked = set()
        self.run_id = None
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
        route, problem = [], None
        if self.interrupted:
            problem = INTERRUPTED
        elif at is not None or not self._active:
            try:
                route = [asdict(leg) for leg in graph.route(at, self.destination)]
            except ValueError as exc:
                problem = str(exc)
        camera = next((k for k in self._manifest if self._fleet.robots[k].online), None)
        # A raw skill dispatch can supersede an earlier delivery.
        latest = next(reversed(self._fleet.runs), None)
        run = self._fleet.runs.get(self.run_id) if latest == self.run_id else None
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
                "verified": not self.interrupted
                and at == self.destination
                and (run is None or run.status == "succeeded"),
                "route": route,
                "problem": problem,
                "run_id": run.id if run else None,
            }
        }

    def _require_idle(self):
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
            self.destination, self.blocked, self.run_id = destination, blocked, None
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
        run = self._fleet.dispatch(plan)
        self.run_id = run.id
        return run
