"""Single unified MCP surface. The agent plans; the harness validates, schedules and verifies."""

import asyncio

from mcp.server.fastmcp import FastMCP, Image
from mcp.types import CallToolResult, TextContent
from pydantic import StrictInt

from .contracts import Plan, Task
from .fleet import Fleet
from .interactive import InteractiveBackend, run_summary
from .sim import CAMERA


def create_mcp(fleet: Fleet) -> FastMCP:
    """Expose one consistent MCP toolset across every backend."""
    server = FastMCP(
        "rharness",
        stateless_http=True,
        json_response=True,
        instructions=(
            "Discover robots and world state before planning. Validate with validate_plan, "
            "then dispatch through dispatch_plan or dispatch_skill. Wait for events or pass "
            "wait=true, inspect measured results and replan from observed state."
        ),
    )

    def world() -> dict:
        view = getattr(fleet.backend, "world_view", None)
        return view(fleet) if view else fleet.summary()

    tools: list[str] = []

    def tool(fn):
        tools.append(fn.__name__)
        return server.tool()(fn)

    @tool
    async def list_robots() -> list[dict[str, object]]:
        """Discover live namespaces, policies, camera names and closed skill schemas."""
        fleet.emit("tool", "list_robots")
        return [r.view() for r in fleet.robots.values()]

    @tool
    async def get_world_state() -> dict[str, object]:
        """Return world entities, robots, locks, blocked zones, runs, cursor and revision."""
        fleet.emit("tool", "get_world_state")
        return world()

    @tool
    async def validate_plan(
        plan: Plan, expected_revision: StrictInt | None = None
    ) -> dict[str, object]:
        """Dry-run whole-plan validation without creating a run or changing state."""
        fleet.emit("tool", f"validate_plan · {plan.goal}")
        return fleet.validate(plan, expected_revision=expected_revision)

    @tool
    async def dispatch_plan(
        plan: Plan, expected_revision: StrictInt | None = None
    ) -> dict[str, object]:
        """Validate and enqueue a complete task DAG atomically. Independent tasks run in parallel."""
        fleet.emit("tool", f"dispatch_plan · {plan.goal}")
        run = fleet.dispatch(plan, expected_revision=expected_revision)
        return {"run_id": run.id, "cursor": fleet.cursor, "status": run.status}

    @tool
    async def dispatch_skill(
        robot: str,
        skill: str,
        params: dict,
        timeout_s: float = 60,
        expected_revision: StrictInt | None = None,
        wait: bool = False,
    ) -> dict[str, object]:
        """Enqueue one registered skill. Pass expected_revision and wait=true for stepped control."""
        fleet.emit("tool", f"dispatch_skill · {robot} / {skill}")
        if wait and isinstance(fleet.backend, InteractiveBackend):
            return await fleet.backend.act(expected_revision, robot, skill, params)
        task = Task(id="action", robot=robot, skill=skill, params=params, timeout_s=timeout_s)
        run = fleet.dispatch(Plan(goal=skill, tasks=[task]), expected_revision=expected_revision)
        if not wait:
            return {
                "run_id": run.id,
                "task_id": task.id,
                "cursor": fleet.cursor,
                "status": run.status,
            }
        job = run.jobs[task.id]
        try:
            while run.status == "running":
                await fleet.wait_for_update(fleet.revision)
        except asyncio.CancelledError:
            fleet.cancel(run.id)
            raise
        return {
            "run_id": run.id,
            "task_id": task.id,
            "cursor": fleet.cursor,
            "status": job.status,
            "message": job.message,
            "world": world(),
        }

    @tool
    async def cancel_skill(run_id: str, task_id: str | None = None) -> dict[str, object]:
        """Request cancellation of a task or the whole run. Wait for terminal confirmation."""
        fleet.emit("tool", f"cancel_skill · {run_id} / {task_id or 'all'}")
        run = fleet.cancel(run_id, task_id)
        if isinstance(fleet.backend, InteractiveBackend):
            return run_summary(run)
        return run.view()

    @tool
    async def wait_for_event(after: int, timeout_s: float = 25) -> dict[str, object]:
        """Wait for a terminal result, environment change or fault. Progress will not wake you."""
        fleet.emit("tool", f"wait_for_event · after {after}")
        update = await fleet.wait_for_event(after, timeout_s)
        return {**update, "world": world()}

    @tool
    async def get_snapshot(robot: str, camera: str = CAMERA) -> Image:
        """Return the current JPEG as MCP image content for visual verification."""
        fleet.emit("tool", f"get_snapshot · {robot} / {camera}")
        capture = getattr(fleet.backend, "capture", None)
        if capture is not None and camera == CAMERA:
            return Image(data=await capture(robot), format="jpeg")
        return Image(data=fleet.snapshot(robot, camera), format="jpeg")

    sensors = getattr(fleet.backend, "sensors", None)
    if sensors is not None:

        @tool
        async def read_sensor(source_id: str) -> CallToolResult:
            """Read independent source metadata, with image content only for a fresh camera."""
            fleet.emit("tool", f"read_sensor · {source_id}")
            sample = sensors.observe(source_id)
            content = [TextContent(type="text", text=sample.metadata.model_dump_json())]
            if sample.jpeg:
                content.append(Image(data=sample.jpeg, format="jpeg").to_image_content())
            return CallToolResult(
                content=content, structuredContent=sample.metadata.model_dump(mode="json")
            )

    fleet.tools = tools
    return server
