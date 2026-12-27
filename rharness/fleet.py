"""Plan validation, resource admission, supervision and outcome verification."""

from __future__ import annotations

import asyncio
import math
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from graphlib import TopologicalSorter
from time import monotonic
from uuid import uuid4

from pydantic import ValidationError

from .board import Board
from .contracts import (
    Backend,
    Check,
    Entity,
    Manifest,
    Plan,
    Result,
    Skill,
    StopUnconfirmed,
    Task,
    TaskRef,
)
from .sensors import Reading, SensorStore
from .site import Interlock, Site

ACTIVE = {"running", "cancelling"}
PENDING = ACTIVE | {"queued", "verifying"}
RESERVED_TELEMETRY_KEYS = frozenset(
    {
        "backend",
        "revision",
        "cursor",
        "agent",
        "robots",
        "runs",
        "zones",
        "locks",
        "quarantine",
        "events",
        "entities",
        "site",
        "sensors",
        "entry",
    }
)


def can_admit_job(
    *,
    robot: str,
    zones: tuple[str, ...] | frozenset[str],
    deps_succeeded: bool,
    online: bool,
    autonomous: bool,
    busy_robots: set[str] | frozenset[str],
    quarantined_robots: set[str] | frozenset[str],
    quarantined_zones: set[str] | frozenset[str],
    zone_holders: dict[str, set[str] | frozenset[str]],
    denied_zones: set[str] | frozenset[str],
) -> bool:
    """Pure admission predicate. A robot may enter zones it alone already occupies."""
    if not (deps_succeeded and online and autonomous):
        return False
    if robot in busy_robots or robot in quarantined_robots:
        return False
    for zone in zones:
        if zone in quarantined_zones or zone in denied_zones:
            return False
        if any(holder != robot for holder in zone_holders.get(zone, ())):
            return False
    return True


class _BackendFleetProxy:
    """Scope one sub-backend inside a CompositeBackend to the robots it registered."""

    def __init__(self, fleet: Fleet, composite: CompositeBackend, index: int, backend: Backend):
        self._fleet = fleet
        self._composite = composite
        self._index = index
        self._backend = backend

    def register(self, manifest: Manifest) -> None:
        owner = self._composite._owners.get(manifest.id)
        if owner is not None and owner is not self._backend:
            raise ValueError(f"robot {manifest.id} is already owned by another backend")
        self._composite._owners[manifest.id] = self._backend
        self._fleet.register(manifest)

    def observe(self, robot: str, **kwargs) -> None:
        if self._composite._owners.get(robot) is self._backend:
            self._fleet.observe(robot, **kwargs)

    def frame(self, robot: str, camera: str, jpeg: bytes) -> None:
        if self._composite._owners.get(robot) is self._backend:
            self._fleet.frame(robot, camera, jpeg)

    def install(self, site: Site, *, namespace: str = "default") -> None:
        self._fleet.install(site, namespace=f"b{self._index}:{namespace}")

    def set_entities(
        self, entities: Iterable[Entity], *, namespace: str = "default", baseline: bool = False
    ) -> None:
        self._fleet.set_entities(
            entities, namespace=f"b{self._index}:{namespace}", baseline=baseline
        )

    def __getattr__(self, name: str):
        """Everything not scoped above is shared, such as sensors, events and runs."""
        return getattr(self._fleet, name)

    def __setattr__(self, name: str, value) -> None:
        if name.startswith("_"):
            object.__setattr__(self, name, value)
        else:
            setattr(self._fleet, name, value)


class CompositeBackend:
    """Route fleet operations across multiple backends with exclusive robot ownership."""

    name = "composite"

    def __init__(self, backends: Sequence[Backend]) -> None:
        if not backends:
            raise ValueError("provide at least one backend")
        self.backends = tuple(backends)
        self._owners: dict[str, Backend] = {}
        self._started: list[Backend] = []

    async def start(self, fleet: Fleet) -> None:
        self._started = []
        try:
            for index, backend in enumerate(self.backends):
                proxy = _BackendFleetProxy(fleet, self, index, backend)
                await backend.start(proxy)
                self._started.append(backend)
        except BaseException:
            await self.close()
            raise

    async def close(self) -> None:
        first_error: BaseException | None = None
        while self._started:
            backend = self._started.pop()
            try:
                await backend.close()
            except BaseException as exc:
                if first_error is None:
                    first_error = exc
        self._owners.clear()
        if first_error is not None:
            raise first_error

    def owner(self, robot: str) -> Backend:
        backend = self._owners.get(robot)
        if backend is None:
            raise ValueError(f"{robot} unavailable")
        return backend

    async def capture(self, robot: str, camera: str) -> bytes | None:
        capture = getattr(self.owner(robot), "capture", None)
        return await capture(robot, camera) if capture else None

    def validate_plan(self, tasks: list[Task]) -> None:
        slices: dict[int, tuple[Backend, list[Task]]] = {}
        for task in tasks:
            backend = self.owner(task.robot)
            key = id(backend)
            if key not in slices:
                slices[key] = (backend, [])
            slices[key][1].append(task)
        for backend, sub_tasks in slices.values():
            validator = getattr(backend, "validate_plan", None)
            if validator:
                validator(sub_tasks)

    def telemetry(self) -> dict:
        merged: dict = {}
        for backend in self.backends:
            fn = getattr(backend, "telemetry", None)
            if not fn:
                continue
            data = fn()
            for key, value in data.items():
                if key in RESERVED_TELEMETRY_KEYS:
                    raise ValueError(f"backend telemetry key {key!r} is reserved")
                if key in merged:
                    raise ValueError(f"duplicate backend telemetry key {key!r}")
                merged[key] = value
        return merged

    def install_routes(self, app, fleet: Fleet, controls) -> None:
        for backend in self.backends:
            hook = getattr(backend, "install_routes", None)
            if hook is not None:
                hook(app, fleet, controls)

    async def execute(
        self,
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float,
        feedback,
        cancel: asyncio.Event,
    ):
        return await self.owner(robot).execute(robot, skill, params, timeout_s, feedback, cancel)


def _brief_reading(reading: Reading) -> float | str | None:
    """A sensor's value, or in words why there is none to trust."""
    if reading.source.kind == "camera":
        return f"camera, {reading.status}"
    if reading.status == "fresh":
        return reading.value
    if reading.status == "stale":
        return f"stale, last {reading.value} {reading.age_s:.0f} s ago"
    return "no reading"


@dataclass
class Job:
    spec: Task
    contract: Skill
    zones: tuple[str, ...]
    status: str = "queued"
    progress: float = 0
    message: str = "Waiting for dependencies or resources"
    image_uri: str | None = None
    image: bytes | None = None
    stop: asyncio.Event = field(default_factory=asyncio.Event)
    outcome: str | None = None
    deadline: float = 0
    finished_seq: int = 0
    worker: asyncio.Task | None = None
    data: dict = field(default_factory=dict)
    checks: list[dict] = field(default_factory=list)
    held: str | None = None  # The interlock this queued task is waiting on.

    def view(self) -> dict:
        return {
            **self.spec.model_dump(exclude={"expect"}),
            "expect": [str(check) for check in self.spec.expect],
            "checks": self.checks,
            "zones": list(self.zones),
            "status": self.status,
            "progress": self.progress,
            "message": self.message,
            "image_uri": self.image_uri,
        }


@dataclass
class Run:
    goal: str
    jobs: dict[str, Job]
    id: str = field(default_factory=lambda: uuid4().hex[:16])

    @property
    def status(self) -> str:
        states = {j.status for j in self.jobs.values()}
        if states & PENDING:
            return "running"
        if states & {"failed", "timed_out"}:
            return "failed"
        if "cancelled" in states:
            return "cancelled"
        # Here a blocked task's prerequisite failed in another run: this run did not finish.
        return "failed" if "blocked" in states else "succeeded"

    @property
    def finished_seq(self) -> int:
        return max(job.finished_seq for job in self.jobs.values())

    def view(self) -> dict:
        return {
            "id": self.id,
            "goal": self.goal,
            "status": self.status,
            "tasks": [j.view() for j in self.jobs.values()],
        }

    def brief(self, *, since: int = 0) -> dict:
        """The agent's view: what each task is doing and why, without echoing the plan.

        A task that had already succeeded at cursor ``since`` shows only its status.
        """
        tasks = {}
        for key, job in self.jobs.items():
            if job.status == "succeeded" and job.finished_seq <= since:
                tasks[key] = {"status": job.status}
                continue
            tasks[key] = {"robot": job.spec.robot, "status": job.status, "message": job.message}
            if job.status == "running":
                tasks[key]["progress"] = round(job.progress, 2)
            if job.checks:
                tasks[key]["checks"] = job.checks
        return {"id": self.id, "goal": self.goal, "status": self.status, "tasks": tasks}


class Fleet(Board):
    def __init__(
        self,
        backend: Backend | Sequence[Backend],
        *,
        site: Site | None = None,
        heartbeat_s: float = 3,
        grace_s: float = 2,
        agent: str = "External MCP agent",
    ) -> None:
        super().__init__()
        self.sensors = SensorStore()
        self.sites: dict[str, Site] = {}
        self._tripped: set[tuple[str, str, str]] = set()
        self._lock_denials: list[tuple[Interlock, str]] = []
        self._denials: dict[str, str] = {}
        self._alarms: dict[str, bool] = {}
        if site is not None:
            self.install(site, namespace="config")
        if isinstance(backend, Sequence) and not isinstance(backend, (str, bytes)):
            self.backend: Backend = CompositeBackend(backend)
        else:
            self.backend = backend
        self.agent = agent
        self.tools: list[str] = []
        self.heartbeat_s = heartbeat_s
        self.grace_s = grace_s
        self.runs: dict[str, Run] = {}
        self.quarantine: dict[str, tuple[str, ...]] = {}
        self._monitor: asyncio.Task | None = None
        self.closing = False
        self.resetting = False

    async def start(self) -> None:
        await self.backend.start(self)
        self._monitor = asyncio.create_task(self._supervise())

    def begin_shutdown(self) -> None:
        """Stop every robot and wake long-lived clients before the server drains.

        The server waits for open requests first, and an agent may hold one until its task ends.
        """
        if not self.closing:
            self.closing = True
            self.emit("server", "Server shutting down", wake=True)
            for run in self.runs.values():
                self.cancel(run.id, reason="Cancelled by the server shutting down")

    async def close(self) -> None:
        self.begin_shutdown()
        workers = [j.worker for j in self._jobs() if j.worker and not j.worker.done()]
        if workers:
            await asyncio.wait(workers, timeout=self.grace_s + 0.2)
            for worker in workers:
                worker.cancel()
            await asyncio.gather(*workers, return_exceptions=True)
        if self._monitor:
            self._monitor.cancel()
            await asyncio.gather(self._monitor, return_exceptions=True)
        await self.backend.close()

    def _jobs(self):
        return (j for run in self.runs.values() for j in run.jobs.values())

    def _completed_runs(self) -> list[Run]:
        return sorted(
            (run for run in self.runs.values() if run.status != "running"),
            key=lambda run: run.finished_seq,
        )

    def install(self, site: Site, *, namespace: str = "default") -> None:
        """Add or replace a site's sensors, zones, interlocks and paperwork."""
        site = Site.model_validate(site.model_dump())
        old = self.sites.get(namespace)
        self.sensors.configure(site.sensors, owner=namespace)
        self.sites[namespace] = site
        self.set_entities(site.entities, namespace=f"site:{namespace}", baseline=True)
        self._tripped = {key for key in self._tripped if key[0] != namespace}
        for source in old.sensors if old else ():
            self._alarms.pop(source.id, None)
        for source in site.sensors:
            self._alarms.pop(source.id, None)
        self._lock_denials, self._denials = self._evaluate_interlocks()
        self.changed(world=True)

    @property
    def interlocks(self) -> list[Interlock]:
        return [lock for site in self.sites.values() for lock in site.interlocks]

    def _evaluate_interlocks(self) -> tuple[list[tuple[Interlock, str]], dict[str, str]]:
        """Why each interlocked zone currently refuses robots without an exempt rating."""
        entries: list[tuple[Interlock, str]] = []
        grouped: dict[str, list[str]] = {}
        for namespace, site in self.sites.items():
            for lock in site.interlocks:
                readings = [self.sensors.read(sensor) for sensor in lock.sensors]
                known = [r for r in readings if r.value is not None]
                key = (namespace, lock.zone, ",".join(lock.sensors))
                reopen = lock.reopen_below()
                limit = reopen if key in self._tripped else lock.below
                # An expired reading cannot open a zone, but a high one still keeps it shut.
                # Otherwise waiting would clear a danger that nobody has measured again.
                worst = max(known, key=lambda r: r.value, default=None)
                if worst is not None and worst.value >= limit:
                    self._tripped.add(key)
                    name = worst.source.id
                    value = f"{worst.value:g} {worst.source.unit}".strip()
                    tail = (
                        f", limit {lock.below:g}, reopens below {reopen:g}"
                        if reopen < lock.below
                        else f", limit {lock.below:g}"
                    )
                    reason = (
                        f"{name} reads {value}"
                        if worst.status == "fresh"
                        else f"{name} last read {value} and has expired, so it needs a new reading"
                    ) + tail
                    entries.append((lock, reason))
                    grouped.setdefault(lock.zone, []).append(reason)
                elif all(r.status != "fresh" for r in readings):
                    names = ", ".join(lock.sensors)
                    reason = f"no fresh reading from {names}"
                    entries.append((lock, reason))
                    grouped.setdefault(lock.zone, []).append(reason)
                else:
                    self._tripped.discard(key)
        return entries, {zone: "; ".join(reasons) for zone, reasons in grouped.items()}

    def denied(self, robot: str) -> dict[str, str]:
        """Zones this robot may not enter now, with the reason for each."""
        ratings = set(self.robots[robot].manifest.ratings)
        reasons: dict[str, list[str]] = {}
        for lock, reason in self._lock_denials:
            if lock.exempt not in ratings:
                reasons.setdefault(lock.zone, []).append(reason)
        return {zone: "; ".join(parts) for zone, parts in reasons.items()}

    async def capture(self, robot: str, camera: str) -> bytes:
        """The newest frame: rendered now if the backend can, else the last one pushed."""
        entry = self.robots.get(robot)
        if entry is None or not entry.online or camera not in entry.manifest.cameras:
            raise ValueError("camera unavailable")
        capture = getattr(self.backend, "capture", None)
        jpeg = await capture(robot, camera) if capture else None
        return jpeg if jpeg is not None else self.snapshot(robot, camera)

    def zone_holders(self) -> dict[str, set[str]]:
        """All robots holding each zone: quarantine, active tasks, teleop, or persistent occupancy.

        A robot that goes offline does not leave its zones, so it holds them until it reports
        again or a person releases them.
        """
        holders: dict[str, set[str]] = {}
        for robot, zones in self.quarantine.items():
            for zone in zones:
                holders.setdefault(zone, set()).add(robot)
        for job in self._jobs():
            if job.status in ACTIVE:
                for zone in job.zones:
                    holders.setdefault(zone, set()).add(job.spec.robot)
        for robot, r in self.robots.items():
            if r.manifest.mode == "teleop":
                for skill in r.manifest.skills:
                    for zone in skill.possible_zones():
                        holders.setdefault(zone, set()).add(robot)
            for zone in r.occupied_zones:
                holders.setdefault(zone, set()).add(robot)
        return holders

    def resources(self) -> tuple[set[str], dict[str, str]]:
        # A quarantined action may still occupy the zone even after the run ended.
        busy: set[str] = set(self.quarantine)
        locks: dict[str, str] = {}
        for robot, zones in self.quarantine.items():
            for zone in zones:
                locks.setdefault(zone, robot)
        for job in self._jobs():
            if job.status in ACTIVE:
                busy.add(job.spec.robot)
                for zone in job.zones:
                    locks.setdefault(zone, job.spec.robot)
        for robot, r in self.robots.items():
            if r.manifest.mode == "teleop":
                busy.add(robot)
                for skill in r.manifest.skills:
                    for zone in skill.possible_zones():
                        locks.setdefault(zone, robot)
        for robot, r in self.robots.items():
            for zone in r.occupied_zones:
                locks.setdefault(zone, robot)
        return busy, locks

    def register(self, manifest: Manifest) -> None:
        before = self.revision
        robot = self.robots.get(manifest.id)
        if robot and robot.manifest == manifest:
            super().register(robot.manifest)
        else:
            super().register(Manifest.model_validate(manifest.model_dump(warnings=False)))
        if self.revision != before:
            self._schedule()

    def observe(
        self,
        robot: str,
        *,
        pose: list[float] | None = None,
        joints: dict[str, float] | None = None,
        occupied_zones: Iterable[str] | None = None,
    ) -> None:
        entry = self.robots.get(robot)
        before = entry.occupied_zones if entry else None
        super().observe(robot, pose=pose, joints=joints, occupied_zones=occupied_zones)
        if entry is not None and entry.occupied_zones != before:
            self._schedule()

    def _compile_plan(
        self, plan: Plan, *, expected_revision: int | None = None
    ) -> tuple[Plan, dict[str, Job], list[str]]:
        """Validate a plan without mutating fleet or backend state."""
        if self.closing or self.resetting:
            raise ValueError("fleet unavailable during shutdown or scene reset")
        if sum(r.status == "running" for r in self.runs.values()) >= 8:
            raise ValueError("too many active missions")
        plan = Plan.model_validate(plan.model_dump(warnings=False))
        specs = {s.id: s for s in plan.tasks}
        jobs: dict[str, Job] = {}
        ancestors: dict[str, set[str]] = {}
        holders = self.zone_holders()
        q_zones = {z for zs in self.quarantine.values() for z in zs}
        warnings: list[str] = []
        for key in TopologicalSorter({s.id: s.depends_on for s in plan.tasks}).static_order():
            spec = specs[key]
            robot = self.robots.get(spec.robot)
            if not robot or not robot.online or spec.robot in self.quarantine:
                raise ValueError(f"{spec.robot} unavailable")
            if robot.manifest.mode != "autonomous":
                raise ValueError(f"{spec.robot} in manual control")
            contract = robot.manifest.skill(spec.skill)
            zones = contract.resolve(spec.params)
            for check in spec.expect:
                self._subject(check)
            if set(zones).intersection(q_zones):
                raise ValueError("required zone quarantined")
            prior = (
                set().union(*(ancestors[d] for d in spec.depends_on)) if spec.depends_on else set()
            )
            prior_robots = {jobs[d].spec.robot for d in prior}
            for ref in spec.after_tasks:
                ref_run = self.runs.get(ref.run_id)
                ref_job = ref_run.jobs.get(ref.task_id) if ref_run else None
                if ref_job is None:
                    raise ValueError(f"{spec.id}: unknown prerequisite {ref.run_id}/{ref.task_id}")
                if ref_job.status not in PENDING and ref_job.status != "succeeded":
                    raise ValueError(
                        f"{spec.id}: prerequisite {ref.run_id}/{ref.task_id} "
                        f"did not succeed ({ref_job.status})"
                    )
                prior_robots.add(ref_job.spec.robot)
            denied = self.denied(spec.robot)
            for zone in zones:
                if zone in denied:
                    warnings.append(
                        f"{spec.id}: {spec.robot} will wait for {zone} entry ({denied[zone]})"
                    )
                for other in sorted(holders.get(zone, ())):
                    if other != spec.robot and other not in prior_robots:
                        warnings.append(f"{spec.id}: zone {zone} is currently occupied by {other}")
            ancestors[key] = prior | set(spec.depends_on)
            jobs[key] = Job(spec, contract, zones)
        if validate_plan := getattr(self.backend, "validate_plan", None):
            validate_plan([job.spec for job in jobs.values()])
        if expected_revision is not None and expected_revision != self.world_revision:
            raise ValueError("Stale revision, observe before acting")
        return plan, jobs, warnings

    def _subject(self, check: Check):
        """The measured value behind a check, or None without fresh evidence."""
        if check.sensor is not None:
            reading = self.sensors.read(check.sensor)
            if reading.source.kind != "scalar":
                raise ValueError(f"{check.sensor} is not a scalar source")
            return reading.value if reading.status == "fresh" else None
        entity = self.entities.get(check.entity)
        if entity is None:
            raise ValueError(f"unknown entity {check.entity}")
        if check.attribute not in entity.attributes:
            raise ValueError(f"{check.entity} has no attribute {check.attribute}")
        return entity.attributes[check.attribute]

    def validate(self, plan: Plan, *, expected_revision: int | None = None) -> dict:
        """Dry-run whole-plan validation. Leaves fleet and backend state untouched."""
        try:
            _, jobs, warnings = self._compile_plan(plan, expected_revision=expected_revision)
        except (ValueError, ValidationError) as exc:
            return {"valid": False, "order": [], "zones": {}, "warnings": [], "error": str(exc)}
        return {
            "valid": True,
            "order": list(jobs),
            "zones": {key: list(job.zones) for key, job in jobs.items()},
            "warnings": warnings,
            "error": None,
        }

    def _ref_status(self, ref: TaskRef) -> str:
        run = self.runs.get(ref.run_id)
        job = run.jobs.get(ref.task_id) if run else None
        return job.status if job else "failed"

    def dispatch(self, plan: Plan, *, expected_revision: int | None = None) -> Run:
        plan, jobs, _ = self._compile_plan(plan, expected_revision=expected_revision)
        run = Run(plan.goal, jobs)
        if len(self.runs) >= 24:
            pinned = {
                ref.run_id
                for job in self._jobs()
                if job.status in PENDING
                for ref in job.spec.after_tasks
            }
            evict = next((r for r in self._completed_runs() if r.id not in pinned), None)
            if evict is None:
                raise ValueError("cannot retain more completed runs pinned by active prerequisites")
            del self.runs[evict.id]
        self.runs[run.id] = run
        self.emit("mission", f"Accepted · {run.goal}")
        self._schedule()
        return run

    def clear_quarantine(self, robot: str, *, reason: str = "Operator confirmed stop") -> None:
        """Operator-only clearance after confirming a quarantined robot has stopped."""
        if robot not in self.quarantine:
            raise ValueError(f"{robot} is not quarantined")
        if any(job.spec.robot == robot and job.status in ACTIVE for job in self._jobs()):
            raise ValueError(f"{robot} still has an active task")
        del self.quarantine[robot]
        self.emit("safety", f"{robot} quarantine cleared · {reason}", wake=True)
        self._schedule()

    def release_zones(self, robot: str) -> None:
        """Operator-only release after confirming that an offline robot has left its zones."""
        entry = self.robots.get(robot)
        if entry is None or entry.online or not entry.occupied_zones:
            raise ValueError(f"{robot} is not an offline robot that holds zones")
        if robot in self.quarantine or robot in self._working():
            raise ValueError(f"{robot} is quarantined or still has an active task")
        zones, entry.occupied_zones = sorted(entry.occupied_zones), frozenset()
        self.emit("safety", f"{robot} offline · {', '.join(zones)} released by a person", wake=True)
        self._schedule()

    def _schedule(self) -> None:
        """No await inside admission. One event loop owns all reservations."""
        if self.closing:
            return
        busy, _ = self.resources()
        holders = self.zone_holders()
        q_robots = set(self.quarantine)
        q_zones = {z for zs in self.quarantine.values() for z in zs}
        queued = [
            (run_idx, job_idx, run, job)
            for run_idx, run in enumerate(self.runs.values())
            for job_idx, job in enumerate(run.jobs.values())
            if job.status == "queued"
        ]
        queued.sort(key=lambda item: (-item[3].spec.priority, item[0], item[1]))
        for _, _, run, job in queued:
            spec = job.spec
            deps = [run.jobs[k].status for k in spec.depends_on] + [
                self._ref_status(ref) for ref in spec.after_tasks
            ]
            robot = self.robots[spec.robot]
            if any(s not in PENDING and s != "succeeded" for s in deps):
                self._finish(job, "blocked", "Prerequisite did not succeed")
            elif not robot.online or spec.robot in q_robots or any(z in q_zones for z in job.zones):
                self._finish(job, "failed", "Robot or zone unavailable")
            elif job.contract not in robot.manifest.skills:
                self._finish(job, "failed", "Skill contract changed during queueing")
            elif all(s == "succeeded" for s in deps):
                denied = self.denied(spec.robot)
                if can_admit_job(
                    robot=spec.robot,
                    zones=job.zones,
                    deps_succeeded=True,
                    online=robot.online,
                    autonomous=robot.manifest.mode == "autonomous",
                    busy_robots=busy,
                    quarantined_robots=q_robots,
                    quarantined_zones=q_zones,
                    zone_holders=holders,
                    denied_zones=set(denied),
                ):
                    busy.add(spec.robot)
                    for zone in job.zones:
                        holders.setdefault(zone, set()).add(spec.robot)
                    job.status, job.message, job.held = "running", "Starting", None
                    job.deadline = monotonic() + spec.timeout_s
                    job.worker = asyncio.create_task(self._execute(run, job))
                    self.emit("task", f"{spec.robot} started {spec.id}")
                else:
                    self._explain_wait(job, busy, holders, denied)

    def _explain_wait(
        self, job: Job, busy: set[str], holders: dict[str, set[str]], denied: dict[str, str]
    ) -> None:
        """Say why a ready task has not started. Wake the agent when an interlock holds it."""
        robot = job.spec.robot
        zone = next((z for z in job.zones if z in denied), None)
        if zone is not None:
            message = f"Waiting for {zone} entry: {denied[zone]}"
            if job.held != zone:
                job.held = zone
                job.message = message
                self.emit("interlock", f"{robot} · {job.spec.id} held · {message}", wake=True)
        elif robot in busy:
            message = f"Waiting for {robot}"
        else:
            others = {h for z in job.zones for h in holders.get(z, ()) if h != robot}
            names = [h if self.robots[h].online else f"{h} (offline)" for h in sorted(others)]
            message = f"Waiting for {', '.join(names)} to clear {', '.join(job.zones)}"
        job.message = message

    def _finish(self, job: Job, status: str, message: str) -> None:
        job.status, job.message = status, message[:512]
        if status == "succeeded":
            job.progress = 1
        self.emit("task", f"{job.spec.robot} · {job.spec.id} {status} · {job.message}", wake=True)
        job.finished_seq = self.seq

    def _isolate(self, job: Job, reason: str) -> None:
        if job.status not in ACTIVE:
            return
        # The robot may still stand in the zone that it was leaving.
        occupied = self.robots[job.spec.robot].occupied_zones
        self.quarantine[job.spec.robot] = tuple(sorted({*job.zones, *occupied}))
        self.emit("safety", f"{job.spec.robot} quarantined · {reason}", wake=True)
        self._finish(
            job,
            "timed_out" if job.outcome == "timed_out" else "failed",
            f"Stop unconfirmed · {reason}",
        )

    async def _execute(self, run: Run, job: Job) -> None:
        spec = job.spec

        def feedback(progress: float, status: str) -> None:
            if job.status == "running" and math.isfinite(progress):
                job.progress = max(job.progress, min(progress, 1.0))
                job.message = status[:256]
                self.changed()

        try:
            if job.stop.is_set():
                self._finish(job, job.outcome, job.message)
                return
            remaining = job.deadline - monotonic()
            if remaining <= 0:
                self._finish(job, "timed_out", "Action deadline exceeded")
                return
            result = await self.backend.execute(
                spec.robot, spec.skill, spec.params, remaining, feedback, job.stop
            )
            if job.status not in ACTIVE:
                return
            if job.outcome:
                self._finish(job, job.outcome, job.message)
            elif monotonic() >= job.deadline:
                self._finish(job, "timed_out", "Action deadline exceeded")
            else:
                self._record(run, job, result)
                if result.success and spec.expect:
                    # The robot has stopped, so it and its zones are free while we measure.
                    job.status, job.message = "verifying", result.summary[:512]
                    self.changed(world=True)
                    self._schedule()
                    await self._verify(job, result.summary)
                else:
                    self._finish(job, "succeeded" if result.success else "failed", result.summary)
        except asyncio.CancelledError:
            self._isolate(job, "Backend execution cancelled before a terminal result")
            raise
        except StopUnconfirmed as exc:
            self._isolate(job, str(exc))
        except Exception as exc:
            # A driver exception is not evidence that motion stopped.
            self._isolate(job, f"{type(exc).__name__}: {exc}")
        finally:
            self._schedule()

    def _record(self, run: Run, job: Job, result: Result) -> None:
        job.data, job.image, job.image_uri = result.data, result.image, result.image_uri
        frames = self.robots[job.spec.robot].frames
        if job.image is None and not job.image_uri and frames:
            job.image = next(iter(frames.values()))
        if job.image is not None:
            job.image_uri = f"/api/runs/{run.id}/tasks/{job.spec.id}/image.jpg"

    async def _verify(self, job: Job, summary: str) -> None:
        """Measure every expected outcome. A robot's own success report is not enough."""
        checks = job.spec.expect
        started = monotonic()
        since: list[float | None] = [None] * len(checks)
        passed = [False] * len(checks)
        while job.status == "verifying":
            now = monotonic()
            for index, check in enumerate(checks):
                if passed[index]:
                    continue
                try:
                    measured = self._subject(check)
                except ValueError:  # The site or its entities changed under us.
                    measured = None
                if measured is None or not check.passes(measured):
                    since[index] = None
                elif since[index] is None:
                    since[index] = now
                passed[index] = since[index] is not None and now - since[index] >= check.hold_s
                state = {"check": str(check), "measured": measured, "passed": passed[index]}
                if index < len(job.checks):
                    job.checks[index] = state
                else:
                    job.checks.append(state)
            if all(passed):
                self._finish(
                    job, "succeeded", f"{summary} · verified {', '.join(map(str, checks))}"
                )
                return
            late = [
                state
                for state, check, ok in zip(job.checks, checks, passed, strict=True)
                if not ok and now - started >= check.within_s
            ]
            if late:
                detail = "; ".join(
                    f"expected {s['check']}, measured "
                    f"{'nothing fresh' if s['measured'] is None else s['measured']}"
                    for s in late
                )
                self._finish(job, "failed", f"{summary}, but {detail}")
                return
            self.changed()
            await asyncio.sleep(0.1)

    def _request_stop(self, job: Job, outcome: str, message: str) -> None:
        if job.status in ("queued", "verifying"):
            self._finish(job, outcome, message)
        elif job.status == "running":
            job.outcome = outcome
            job.status, job.message = "cancelling", message
            job.deadline = monotonic() + self.grace_s
            job.stop.set()
            self.emit("task", f"{job.spec.id} · stopping · {message}")

    def cancel(self, run_id: str, task_id: str | None = None, *, reason: str = "Cancelled") -> Run:
        """Stop one task or a whole run. ``reason`` tells people and agents who asked."""
        run = self.runs.get(run_id)
        if not run or (task_id is not None and task_id not in run.jobs):
            raise ValueError("unknown run or task")
        for job in run.jobs.values():
            if task_id is None or task_id == job.spec.id:
                self._request_stop(job, "cancelled", reason)
        self._schedule()
        return run

    async def _supervise(self) -> None:
        while True:
            await asyncio.sleep(0.05)
            revision = self.revision
            now = monotonic()
            for key, robot in self.robots.items():
                if robot.online and now - robot.last_seen > self.heartbeat_s:
                    robot.online = False
                    robot.frames.clear()
                    self.emit("robot", f"{key} offline · heartbeat lost", wake=True)
            self._watch_sensors()
            for job in self._jobs():
                if job.status == "running":
                    if not self.robots[job.spec.robot].online:
                        self._request_stop(job, "failed", "Heartbeat lost")
                    elif now >= job.deadline:
                        self._request_stop(job, "timed_out", "Action deadline exceeded")
                elif job.status == "cancelling" and now >= job.deadline:
                    self._isolate(job, "Cancellation deadline exceeded")
                    job.worker.cancel()
            if self.revision != revision:
                self._schedule()

    def _watch_sensors(self) -> None:
        """Turn threshold crossings into events. Values alone never wake the agent."""
        for reading in self.sensors.readings():
            source = reading.source
            if reading.status != "fresh" or reading.value is None:
                continue
            was = self._alarms.get(source.id, False)
            # Once raised, an alarm clears 5% inside its limit, so noise cannot flap it.
            margin = 0.05 if was else 0.0
            high, low = source.alarm_above, source.alarm_below
            alarmed = (high is not None and reading.value > high - abs(high) * margin) or (
                low is not None and reading.value < low + abs(low) * margin
            )
            if alarmed != was:
                self._alarms[source.id] = alarmed
                word = "alarm" if alarmed else "back to normal"
                value = f"{reading.value:g} {source.unit}".strip()
                self.emit("sensor", f"{source.id} {word} · {value}", wake=True)
        lock_denials, denials = self._evaluate_interlocks()
        if denials.keys() != self._denials.keys():
            for zone in sorted(denials.keys() ^ self._denials.keys()):
                state = f"closed: {denials[zone]}" if zone in denials else "open"
                # No wake: a held task already woke the agent, and starts by itself on opening.
                self.emit("interlock", f"{zone} entry {state}")
        elif denials != self._denials or lock_denials != self._lock_denials:
            self.changed()
        self._lock_denials, self._denials = lock_denials, denials

    def clear_history(self) -> None:
        """Forget finished runs, for an operator starting over on a fresh scene."""
        if any(run.status == "running" for run in self.runs.values()):
            raise ValueError("Finish the current mission first")
        self.runs.clear()
        self._entity_changes.clear()
        self._entities_read = False

    def state(self) -> dict:
        """Everything the operator console shows."""
        return {
            **getattr(self.backend, "telemetry", dict)(),
            "backend": getattr(self.backend, "name", "ros"),
            "revision": self.revision,
            "cursor": self.cursor,
            "agent": {
                "name": self.agent,
                "tools": self.tools,
                "namespaces": [f"/{r}" for r, v in self.robots.items() if v.online],
            },
            "robots": [r.view() for r in self.robots.values()],
            "entities": [e.model_dump() for e in self.entities.values()],
            "sensors": [reading.view() for reading in self.sensors.readings()],
            "site": self.describe_site(),
            "entry": self._denials,
            "runs": [run.view() for run in self.runs.values()],
            "zones": sorted(
                {
                    z
                    for r in self.robots.values()
                    for s in r.manifest.skills
                    for z in s.possible_zones()
                }
            ),
            "locks": self.resources()[1],
            "quarantine": self.quarantine,
            "events": list(self.events),
        }

    def describe_site(self) -> dict:
        """The static picture: layout, instruments, entry rules and paperwork."""
        sites = list(self.sites.values())
        return {
            "name": " + ".join(site.name for site in sites),
            "goal": " ".join(site.goal for site in sites if site.goal),
            "zones": [z.model_dump(exclude_none=True) for site in sites for z in site.zones],
            "sensors": [
                s.model_dump(exclude_none=True, exclude={"provenance"})
                for site in sites
                for s in site.sensors
            ],
            "interlocks": [lock.model_dump() for lock in self.interlocks],
            "documents": [d.model_dump() for site in sites for d in site.documents],
        }

    def _working(self) -> dict[str, str]:
        """The task that each busy robot is carrying out."""
        return {
            job.spec.robot: f"{run.id}/{key}"
            for run in self.runs.values()
            for key, job in run.jobs.items()
            if job.status in ACTIVE
        }

    def _recent_runs(self, *, since: int = 0) -> list[Run]:
        """Running work, then the last few runs that finished after cursor ``since``."""
        active = [run for run in self.runs.values() if run.status == "running"]
        return active + [run for run in self._completed_runs()[-3:] if run.finished_seq > since]

    def update(self, *, since: int) -> dict:
        """What an agent needs to react to an event. The layout and readings are in ``world``."""
        working = self._working()
        return {
            "revision": self.world_revision,
            "robots": {
                key: {"online": r.online, "task": working.get(key)}
                for key, r in self.robots.items()
            },
            "alarms": {
                reading.source.id: _brief_reading(reading)
                for reading in self.sensors.readings()
                if self._alarms.get(reading.source.id)
            },
            "entities": self.entity_changes(),
            "zone_holders": {z: sorted(h) for z, h in self.zone_holders().items()},
            "entry_denied": dict(self._denials),
            "quarantine": self.quarantine,
            "runs": [run.brief(since=since) for run in self._recent_runs(since=since)],
        }

    def world(self) -> dict:
        """The agent's compact, current picture. Units and layout come from describe_site."""
        self._entities_read = True
        working = self._working()
        return {
            "goal": self.describe_site()["goal"],
            "revision": self.world_revision,
            "cursor": self.cursor,
            "robots": {
                key: {
                    "online": r.online,
                    "mode": r.manifest.mode,
                    "pose_xy_yaw": r.pose,
                    "in_zones": sorted(r.occupied_zones),
                    "task": working.get(key),
                }
                for key, r in self.robots.items()
            },
            "sensors": {r.source.id: _brief_reading(r) for r in self.sensors.readings()},
            "entities": [e.model_dump(exclude_defaults=True) for e in self.entities.values()],
            "zone_holders": {z: sorted(h) for z, h in self.zone_holders().items()},
            "entry_denied": dict(self._denials),
            "quarantine": self.quarantine,
            "runs": [run.brief() for run in self._recent_runs()],
        }
