"""Atomic resource admission, transition handling and action supervision."""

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
from .contracts import Backend, Entity, Manifest, Plan, Skill, StopUnconfirmed, Task, TaskRef

ACTIVE = {"running", "cancelling"}
PENDING = ACTIVE | {"queued"}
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
        "blocked_zones",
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
    blocked_zones: set[str] | frozenset[str],
) -> bool:
    """Pure admission predicate. A robot may enter zones it alone already occupies."""
    if not (deps_succeeded and online and autonomous):
        return False
    if robot in busy_robots or robot in quarantined_robots:
        return False
    for zone in zones:
        if zone in quarantined_zones or zone in blocked_zones:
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

    def set_entities(self, entities: Iterable[Entity], *, namespace: str = "default") -> None:
        self._fleet.set_entities(entities, namespace=f"b{self._index}:{namespace}")

    def change(self, message: str) -> None:
        self._fleet.change(message)

    def emit(self, kind: str, message: str, *, wake: bool = False) -> None:
        self._fleet.emit(kind, message, wake=wake)

    def changed(self) -> None:
        self._fleet.changed()

    async def wait_for_update(self, revision: int) -> None:
        await self._fleet.wait_for_update(revision)

    async def wait_for_event(self, after: int, timeout_s: float) -> dict:
        return await self._fleet.wait_for_event(after, timeout_s)

    def snapshot(self, robot: str, camera: str) -> bytes:
        return self._fleet.snapshot(robot, camera)

    def resources(self) -> tuple[set[str], dict[str, str]]:
        return self._fleet.resources()

    def zone_holders(self) -> dict[str, set[str]]:
        return self._fleet.zone_holders()

    def blocked_zones(self) -> set[str]:
        return self._fleet.blocked_zones()

    @property
    def robots(self):
        return self._fleet.robots

    @property
    def runs(self):
        return self._fleet.runs

    @property
    def quarantine(self):
        return self._fleet.quarantine

    @property
    def entities(self):
        return self._fleet.entities

    @property
    def revision(self) -> int:
        return self._fleet.revision

    @property
    def cursor(self) -> int:
        return self._fleet.cursor

    @property
    def seq(self) -> int:
        return self._fleet.seq

    @property
    def closing(self) -> bool:
        return self._fleet.closing

    @property
    def resetting(self) -> bool:
        return self._fleet.resetting


class CompositeBackend:
    """Route fleet operations across multiple backends with exclusive robot ownership."""

    name = "composite"

    def __init__(self, backends: Sequence[Backend]) -> None:
        if not backends:
            raise ValueError("provide at least one backend")
        self.backends = tuple(backends)
        self._owners: dict[str, Backend] = {}
        self._started: list[Backend] = []
        sensor_stores = [s for b in self.backends if (s := getattr(b, "sensors", None)) is not None]
        self.sensors = sensor_stores[0] if len(sensor_stores) == 1 else None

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

    def task_zones(self, spec: Task, contract: Skill) -> tuple[str, ...]:
        backend = self._owners.get(spec.robot)
        resolver = getattr(backend, "task_zones", None) if backend is not None else None
        return resolver(spec, contract) if resolver else contract.resolve(spec.params)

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

    def blocked_zones(self) -> set[str]:
        blocked: set[str] = set()
        for backend in self.backends:
            fn = getattr(backend, "blocked_zones", None)
            if fn:
                blocked.update(fn())
        return blocked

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

    def view(self) -> dict:
        return {
            **self.spec.model_dump(),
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


class Fleet(Board):
    def __init__(
        self,
        backend: Backend | Sequence[Backend],
        *,
        heartbeat_s: float = 3,
        grace_s: float = 2,
        agent: str = "External MCP agent",
    ) -> None:
        super().__init__()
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
        self._last_blocked: frozenset[str] = frozenset()
        self.closing = False
        self.resetting = False

    async def start(self) -> None:
        await self.backend.start(self)
        self._last_blocked = frozenset(self.blocked_zones())
        self._monitor = asyncio.create_task(self._supervise())

    def begin_shutdown(self) -> None:
        """Stop admission and wake long-lived clients before the server drains."""
        if not self.closing:
            self.closing = True
            self.emit("server", "Server shutting down", wake=True)

    async def close(self) -> None:
        self.begin_shutdown()
        for run in self.runs.values():
            self.cancel(run.id)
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

    def blocked_zones(self) -> set[str]:
        fn = getattr(self.backend, "blocked_zones", None)
        return set(fn()) if fn else set()

    def zone_holders(self) -> dict[str, set[str]]:
        """All robots holding each zone: quarantine, active tasks, teleop, or persistent occupancy."""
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
            if r.online:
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
            if r.online:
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
        blocked = self.blocked_zones()
        q_zones = {z for zs in self.quarantine.values() for z in zs}
        resolver = getattr(self.backend, "task_zones", None)
        warnings: list[str] = []
        for key in TopologicalSorter({s.id: s.depends_on for s in plan.tasks}).static_order():
            spec = specs[key]
            robot = self.robots.get(spec.robot)
            if not robot or not robot.online or spec.robot in self.quarantine:
                raise ValueError(f"{spec.robot} unavailable")
            if robot.manifest.mode != "autonomous":
                raise ValueError(f"{spec.robot} in manual control")
            contract = robot.manifest.skill(spec.skill)
            zones = resolver(spec, contract) if resolver else contract.resolve(spec.params)
            if not set(zones) <= contract.possible_zones():
                raise ValueError(f"{spec.id} resolved undeclared zones")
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
            for zone in zones:
                if zone in blocked:
                    warnings.append(f"{spec.id}: zone {zone} is currently blocked")
                for other in sorted(holders.get(zone, ())):
                    if other != spec.robot and other not in prior_robots:
                        warnings.append(f"{spec.id}: zone {zone} is currently occupied by {other}")
            ancestors[key] = prior | set(spec.depends_on)
            jobs[key] = Job(spec, contract, zones)
        if validate_plan := getattr(self.backend, "validate_plan", None):
            validate_plan([job.spec for job in jobs.values()])
        if check_revision := getattr(self.backend, "check_revision", None):
            check_revision(expected_revision)
        elif expected_revision is not None and expected_revision != self.world_revision:
            raise ValueError("Stale revision, observe before acting")
        return plan, jobs, warnings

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
        if on_dispatch := getattr(self.backend, "on_dispatch", None):
            on_dispatch([job.spec for job in jobs.values()])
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

    def _schedule(self) -> None:
        """No await inside admission. One event loop owns all reservations."""
        if self.closing:
            return
        busy, _ = self.resources()
        holders = self.zone_holders()
        blocked = self.blocked_zones()
        q_robots = set(self.quarantine)
        q_zones = {z for zs in self.quarantine.values() for z in zs}
        fail_blocked = bool(getattr(self.backend, "fail_blocked_jobs", False))
        describe_block = getattr(self.backend, "describe_block", None)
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
                    blocked_zones=blocked,
                ):
                    busy.add(spec.robot)
                    for zone in job.zones:
                        holders.setdefault(zone, set()).add(spec.robot)
                    job.status, job.message = "running", "Starting"
                    job.deadline = monotonic() + spec.timeout_s
                    job.worker = asyncio.create_task(self._execute(run, job))
                    self.emit("task", f"{spec.robot} started {spec.id}")
                elif (
                    fail_blocked and spec.robot not in busy and robot.manifest.mode == "autonomous"
                ):
                    reason = (
                        describe_block(spec)
                        if describe_block
                        else "Required zone is blocked or occupied"
                    )
                    self._finish(job, "failed", reason)

    def _finish(self, job: Job, status: str, message: str) -> None:
        job.status, job.message = status, message[:512]
        if status == "succeeded":
            job.progress = 1
        self.emit("task", f"{job.spec.robot} · {job.spec.id} {status} · {job.message}", wake=True)
        job.finished_seq = self.seq

    def _isolate(self, job: Job, reason: str) -> None:
        if job.status not in ACTIVE:
            return
        self.quarantine[job.spec.robot] = job.zones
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
                job.image_uri = result.image_uri
                frames = self.robots[spec.robot].frames
                if not result.image_uri and frames:
                    job.image = next(iter(frames.values()))
                    job.image_uri = f"/api/runs/{run.id}/tasks/{spec.id}/image.jpg"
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

    def _request_stop(self, job: Job, outcome: str, message: str) -> None:
        if job.status == "queued":
            self._finish(job, outcome, message)
        elif job.status == "running":
            job.outcome = outcome
            job.status, job.message = "cancelling", message
            job.deadline = monotonic() + self.grace_s
            job.stop.set()
            self.emit("task", f"{job.spec.id} · stopping · {message}")

    def cancel(self, run_id: str, task_id: str | None = None) -> Run:
        run = self.runs.get(run_id)
        if not run or (task_id is not None and task_id not in run.jobs):
            raise ValueError("unknown run or task")
        for job in run.jobs.values():
            if task_id is None or task_id == job.spec.id:
                self._request_stop(job, "cancelled", "Cancelled by operator")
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
            blocked = frozenset(self.blocked_zones())
            if blocked != self._last_blocked:
                self._last_blocked = blocked
                self.changed(world=True)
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

    def state(self) -> dict:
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
            "blocked_zones": sorted(self.blocked_zones()),
            "quarantine": self.quarantine,
            "events": list(self.events),
        }

    def summary(self) -> dict:
        state = self.state()
        state.pop("events")
        state.pop("agent")
        # Agents compare against the planning revision, not the display counter.
        state["revision"] = self.world_revision
        active = [run for run in self.runs.values() if run.status == "running"]
        state["runs"] = [run.view() for run in (*active, *self._completed_runs()[-3:])]
        for robot in state["robots"]:
            robot.pop("joints")
            robot["skills"] = [s["name"] for s in robot["skills"]]
        return state
