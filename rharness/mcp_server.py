"""The agent's whole interface. The agent plans; the harness validates, schedules and verifies."""

from __future__ import annotations

import asyncio
import json

from mcp.server.fastmcp import FastMCP, Image
from mcp.types import CallToolResult, TextContent
from pydantic import Field, StrictInt

from .contracts import Check, Plan, Task
from .fleet import PENDING, Fleet

INSTRUCTIONS = (
    "You coordinate a fleet of robots and fixed sensors. Start with describe_site, list_robots "
    "and get_world_state. No single robot or sensor has the whole picture, so combine them. "
    "Validate a task graph with validate_plan, run it with dispatch_plan, then follow it with "
    "wait_for_event. Give tasks 'expect' checks so the harness measures the outcome itself. Read "
    "get_task_result for what a robot found, and replan from what was measured."
)


def _with_image(data: dict, jpeg: bytes | None) -> CallToolResult:
    content = [TextContent(type="text", text=json.dumps(data))]
    if jpeg:
        content.append(Image(data=jpeg, format="jpeg").to_image_content())
    return CallToolResult(content=content, structuredContent=data)


def create_mcp(fleet: Fleet) -> FastMCP:
    """Expose one toolset, whatever mix of simulated and real robots is attached."""
    server = FastMCP("rharness", stateless_http=True, json_response=True, instructions=INSTRUCTIONS)
    tools: list[str] = []

    def tool(fn):
        tools.append(fn.__name__)
        return server.tool()(fn)

    @tool
    async def describe_site() -> dict[str, object]:
        """Static site configuration: goal, zones, sensors, entry interlocks, and documents."""
        fleet.emit("tool", "describe_site")
        return fleet.describe_site()

    @tool
    async def list_robots() -> list[dict[str, object]]:
        """Every robot with its ratings, cameras and skills with parameter schemas."""
        fleet.emit("tool", "list_robots")
        return [r.view() for r in fleet.robots.values()]

    @tool
    async def get_world_state() -> dict[str, object]:
        """Current runtime state: robots, sensor values, entities, entry denials, and recent runs."""
        fleet.emit("tool", "get_world_state")
        return fleet.world()

    @tool
    async def read_sensor(sensor_id: str, window_s: float = 60) -> CallToolResult:
        """One fixed sensor with its recent history, or the image from a fixed camera."""
        fleet.emit("tool", f"read_sensor · {sensor_id}")
        reading = fleet.sensors.read(sensor_id)
        data = reading.view()
        if reading.source.kind == "scalar":
            data["history"] = fleet.sensors.window(sensor_id, window_s)
        return _with_image(data, reading.jpeg)

    @tool
    async def get_snapshot(robot: str, camera: str) -> Image:
        """The current image from one robot's camera."""
        fleet.emit("tool", f"get_snapshot · {robot} / {camera}")
        return Image(data=await fleet.capture(robot, camera), format="jpeg")

    @tool
    async def validate_plan(
        plan: Plan, expected_revision: StrictInt | None = None
    ) -> dict[str, object]:
        """Check a whole task graph without running it. Warnings say what tasks would wait for."""
        fleet.emit("tool", f"validate_plan · {plan.goal}")
        return fleet.validate(plan, expected_revision=expected_revision)

    @tool
    async def dispatch_plan(
        plan: Plan, expected_revision: StrictInt | None = None
    ) -> dict[str, object]:
        """Start a whole task graph. Independent tasks run in parallel; the rest wait their turn."""
        fleet.emit("tool", f"dispatch_plan · {plan.goal}")
        run = fleet.dispatch(plan, expected_revision=expected_revision)
        return {"run_id": run.id, "cursor": fleet.cursor, **run.brief()}

    @tool
    async def dispatch_skill(
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float = 120,
        expect: list[Check] = Field(default_factory=list),  # noqa: B008
        expected_revision: StrictInt | None = None,
        wait: bool = False,
    ) -> CallToolResult:
        """Run one skill. With wait=true, return its evidence when it reaches a final state."""
        fleet.emit("tool", f"dispatch_skill · {robot} / {skill}")
        task = Task(
            id="action", robot=robot, skill=skill, params=params, timeout_s=timeout_s, expect=expect
        )
        run = fleet.dispatch(Plan(goal=skill, tasks=[task]), expected_revision=expected_revision)
        job = run.jobs[task.id]
        if wait:
            try:
                while job.status in PENDING:
                    await fleet.wait_for_update(fleet.revision)
            except asyncio.CancelledError:
                fleet.cancel(run.id, reason="Cancelled: the agent stopped waiting for it")
                raise
        return _with_image({"cursor": fleet.cursor, **_evidence(run, job)}, job.image)

    @tool
    async def get_task_result(run_id: str, task_id: str) -> CallToolResult:
        """What one task measured: its data, its checks and the image the robot took."""
        fleet.emit("tool", f"get_task_result · {task_id}")
        run = fleet.runs.get(run_id)
        job = run.jobs.get(task_id) if run else None
        if job is None:
            raise ValueError("unknown run or task")
        return _with_image(_evidence(run, job), job.image)

    def _evidence(run, job) -> dict:
        return {
            "run_id": run.id,
            "task_id": job.spec.id,
            "robot": job.spec.robot,
            "status": job.status,
            "message": job.message,
            "data": job.data,
            "checks": job.checks,
        }

    @tool
    async def wait_for_event(after: int, timeout_s: float = 25) -> dict[str, object]:
        """Sleep until something matters after this cursor: a result, alarm, interlock or fault.

        Returns the events and what you need to react: tasks, closed zones, sensors in alarm and
        entity values that have changed since the start. Steps you already saw succeed show only
        their status. For the other readings, poses and entities, call get_world_state.
        """
        fleet.emit("tool", f"wait_for_event · after {after}")
        update = await fleet.wait_for_event(after, timeout_s)
        return {**update, "world": fleet.update(since=after)}

    @tool
    async def cancel(run_id: str, task_id: str | None = None) -> dict[str, object]:
        """Stop one task or a whole run. Robots halt and confirm before their zones are freed."""
        fleet.emit("tool", f"cancel · {task_id or run_id}")
        return fleet.cancel(run_id, task_id, reason="Cancelled by the agent").brief()

    fleet.tools = tools
    return server
