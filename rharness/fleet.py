"""Atomic resource admission, transition handling and action supervision."""

from __future__ import annotations

import asyncio
import math
from dataclasses import dataclass, field
from graphlib import TopologicalSorter
from time import monotonic
from uuid import uuid4

from .board import Board
from .contracts import Backend, Manifest, Plan, Skill, StopUnconfirmed, Task

ACTIVE = {"running", "cancelling"}
PENDING = ACTIVE | {"queued"}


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
        return "cancelled" if "cancelled" in states else "succeeded"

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
        backend: Backend,
        *,
        heartbeat_s: float = 3,
        grace_s: float = 2,
        agent: str = "External MCP agent",
    ) -> None:
        super().__init__()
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

    def resources(self) -> tuple[set[str], dict[str, str]]:
        # A quarantined action may still occupy the zone even after the run ended.
        occupied = dict(self.quarantine)
        for job in self._jobs():
            if job.status in ACTIVE:
                occupied[job.spec.robot] = job.zones
        for robot, r in self.robots.items():
            if r.manifest.mode == "teleop":
                manual = {z for s in r.manifest.skills for z in s.possible_zones()}
                occupied[robot] = (*occupied.get(robot, ()), *manual)
        return set(occupied), {z: robot for robot, zones in occupied.items() for z in zones}

    def register(self, manifest: Manifest) -> None:
        before = self.revision
        robot = self.robots.get(manifest.id)
        if robot and robot.manifest == manifest:
            super().register(robot.manifest)
        else:
            super().register(Manifest.model_validate(manifest.model_dump(warnings=False)))
        if self.revision != before:
            self._schedule()

    def dispatch(self, plan: Plan) -> Run:
        if self.closing or self.resetting:
            raise ValueError("fleet unavailable during shutdown or scene reset")
        if sum(r.status == "running" for r in self.runs.values()) >= 8:
            raise ValueError("too many active missions")
        # Validate the entire graph and derive locks from registered skills before any action.
        plan = Plan.model_validate(plan.model_dump(warnings=False))
        specs = {s.id: s for s in plan.tasks}
        jobs = {}
        for key in TopologicalSorter({s.id: s.depends_on for s in plan.tasks}).static_order():
            spec = specs[key]
            robot = self.robots.get(spec.robot)
            if not robot or not robot.online or spec.robot in self.quarantine:
                raise ValueError(f"{spec.robot} unavailable")
            if robot.manifest.mode != "autonomous":
                raise ValueError(f"{spec.robot} in manual control")
            contract = robot.manifest.skill(spec.skill)
            zones = contract.resolve(spec.params)
            if any(set(zones).intersection(held) for held in self.quarantine.values()):
                raise ValueError("required zone quarantined")
            jobs[key] = Job(spec, contract, zones)
        if validate_plan := getattr(self.backend, "validate_plan", None):
            validate_plan([job.spec for job in jobs.values()])
        run = Run(plan.goal, jobs)
        if len(self.runs) >= 24:
            del self.runs[self._completed_runs()[0].id]
        self.runs[run.id] = run
        self.emit("mission", f"Accepted · {run.goal}")
        self._schedule()
        return run

    def _schedule(self) -> None:
        """No await inside admission. One event loop owns all reservations."""
        if self.closing:
            return
        busy, locks = self.resources()
        for run in self.runs.values():
            for job in run.jobs.values():
                if job.status != "queued":
                    continue
                spec = job.spec
                deps = [run.jobs[k].status for k in spec.depends_on]
                robot = self.robots[spec.robot]
                if any(s not in PENDING and s != "succeeded" for s in deps):
                    self._finish(job, "blocked", "Prerequisite did not succeed")
                elif (
                    not robot.online
                    or spec.robot in self.quarantine
                    or any(set(job.zones).intersection(zones) for zones in self.quarantine.values())
                ):
                    self._finish(job, "failed", "Robot or zone unavailable")
                elif job.contract not in robot.manifest.skills:
                    self._finish(job, "failed", "Skill contract changed during queueing")
                elif (
                    all(s == "succeeded" for s in deps)
                    and spec.robot not in busy
                    and not (locks.keys() & set(job.zones))
                ):
                    busy.add(spec.robot)
                    locks.update(dict.fromkeys(job.zones, spec.robot))
                    job.status, job.message = "running", "Starting"
                    job.deadline = monotonic() + spec.timeout_s
                    job.worker = asyncio.create_task(self._execute(run, job))
                    self.emit("task", f"{spec.robot} started {spec.id}")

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

    def summary(self) -> dict:
        state = self.state()
        state.pop("events")
        state.pop("revision")
        state.pop("agent")
        active = [run for run in self.runs.values() if run.status == "running"]
        state["runs"] = [run.view() for run in (*active, *self._completed_runs()[-3:])]
        for robot in state["robots"]:
            robot.pop("joints")
            robot["skills"] = [s["name"] for s in robot["skills"]]
        return state
