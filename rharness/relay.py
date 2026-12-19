"""Shared workcell controls and goal admission for the virtual parcel relay."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import asdict
from itertools import permutations
from secrets import randbelow
from typing import TYPE_CHECKING

from pydantic import Field

from .contracts import Contract, Entity, Task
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


def validate_relay_chain(
    tasks: list[Task], *, parcel_at: str | None, stations, blocked: set[str]
) -> None:
    """Accept only a contiguous chain of transfers that starts where the parcel is."""
    if parcel_at is None:
        raise ValueError("Parcel is not at a verified station")
    at, previous = parcel_at, None
    for task in tasks:
        if previous is not None and previous not in task.depends_on:
            raise ValueError(f"{task.id} must depend on the preceding transfer {previous}")
        source, target = task.params.get("source"), task.params.get("target")
        if source != at:
            raise ValueError(f"{task.id} must pick up the parcel at {at}")
        if not isinstance(target, str) or target not in stations or target == source:
            raise ValueError(f"{task.id} has an invalid transfer target")
        if at in blocked or target in blocked:
            raise ValueError(f"{task.id} uses a blocked station")
        at, previous = target, task.id


class RelayBackend(Simulation):
    name = "relay"
    width, height = 960, 540
    shared_camera = "overview"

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
        observed = await super()._observe(robot)
        self._publish_entities()
        return observed

    def _publish_entities(self) -> None:
        reach = self._reach()
        parcel = self.parcel
        entities = [
            Entity(
                id="parcel",
                kind="parcel",
                label=parcel["name"],
                zone=parcel["at"],
                pose=[round(v, 4) for v in parcel["xyz"]],
                held_by=parcel["held_by"],
                attributes={
                    "destination": self.destination,
                    "verified": parcel["at"] == self.destination and not self.interrupted,
                },
            )
        ]
        entities += [
            Entity(
                id=s.id,
                kind="station",
                label=s.label,
                zone=s.id,
                pose=[round(v, 4) for v in s.xyz],
                attributes={
                    "blocked": s.id in self.blocked,
                    "reachable_by": sorted(reach[s.id]),
                    "is_destination": s.id == self.destination,
                },
            )
            for s in self.stations.values()
        ]
        self._fleet.set_entities(entities, namespace=self.name)

    def _reach(self) -> dict[str, set[str]]:
        """Stations each live autonomous robot can use. This is capability, not a route."""
        reach = {key: set() for key in self.stations}
        for robot_id, robot in self._fleet.robots.items():
            manifest = robot.manifest
            if (
                not robot.online
                or robot_id in self._fleet.quarantine
                or manifest.mode != "autonomous"
            ):
                continue
            for skill in manifest.skills:
                if skill.effect != "relocate":
                    continue
                for source, target in permutations(self.stations, 2):
                    try:
                        skill.resolve({"source": source, "target": target})
                    except ValueError:
                        continue
                    reach[source].add(manifest.id)
                    reach[target].add(manifest.id)
        return reach

    def telemetry(self) -> dict:
        reach = self._reach()
        at = self.parcel["at"]
        latest = next(reversed(self._fleet.runs), None)
        run = self._fleet.runs.get(latest) if latest != self._previous_run_id else None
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
                        "reachable_by": sorted(reach[s.id]),
                    }
                    for s in self.stations.values()
                ],
                "destination": self.destination,
                "verified": not self._fleet.resetting
                and not self.interrupted
                and at == self.destination
                and (run is None or run.status == "succeeded"),
                "problem": INTERRUPTED if self.interrupted else None,
                "run_id": run.id if run else None,
            }
        }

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
            self._publish_entities()
            self._fleet.change(f"Destination · {destination} · blocked {sorted(blocked)}")

    async def target(self, destination: str):
        await self._update(destination, self.blocked)

    async def pad(self, station: str, blocked: bool):
        if len(self._reach().get(station, ())) < 2:
            raise ValueError("Select a shared pad")
        if station in (self.destination, self.parcel["at"]):
            raise ValueError("Cannot block the origin or destination")
        updated = self.blocked | {station} if blocked else self.blocked - {station}
        await self._update(self.destination, updated)

    def validate_plan(self, tasks: list[Task]) -> None:
        """Validate the parcel's complete trajectory in scheduler dependency order."""
        self._require_idle()
        if self.interrupted:
            raise ValueError(INTERRUPTED)
        validate_relay_chain(
            tasks, parcel_at=self.parcel["at"], stations=self.stations, blocked=self.blocked
        )
