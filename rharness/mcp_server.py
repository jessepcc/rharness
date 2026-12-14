"""Thin MCP surface. Planning and interpreting images belong to the connected agent."""

from mcp.server.fastmcp import FastMCP, Image

from .contracts import Plan, Task
from .fleet import Fleet
from .relay import RelayBackend


def create_mcp(fleet: Fleet) -> FastMCP:
    server = FastMCP(
        "rharness",
        stateless_http=True,
        json_response=True,
        instructions="Discover skills before dispatch. Wait for events, then verify results.",
    )

    def tool(fn):
        fleet.tools.append(fn.__name__)
        return server.tool()(fn)

    @tool
    async def list_robots() -> list[dict[str, object]]:
        """Discover live namespaces, policies, camera names and closed skill schemas."""
        fleet.emit("tool", "list_robots")
        return [r.view() for r in fleet.robots.values()]

    @tool
    async def get_world_state() -> dict[str, object]:
        """Return a compact world snapshot, locks, current and recent tasks, and event cursor."""
        fleet.emit("tool", "get_world_state")
        return fleet.summary()

    @tool
    async def dispatch_plan(plan: Plan) -> dict[str, object]:
        """Validate and enqueue a complete task DAG atomically. Independent tasks run in parallel."""
        fleet.emit("tool", f"dispatch_plan · {plan.goal}")
        run = fleet.dispatch(plan)
        return {"run_id": run.id, "cursor": fleet.cursor, "status": run.status}

    @tool
    async def dispatch_skill(
        robot: str, skill: str, params: dict, timeout_s: float = 60
    ) -> dict[str, object]:
        """Enqueue one registered skill. Use dispatch_plan for multiple dependent skills."""
        fleet.emit("tool", f"dispatch_skill · {robot} / {skill}")
        task = Task(id="action", robot=robot, skill=skill, params=params, timeout_s=timeout_s)
        run = fleet.dispatch(Plan(goal=skill, tasks=[task]))
        return {"run_id": run.id, "task_id": task.id, "cursor": fleet.cursor}

    @tool
    async def cancel_skill(run_id: str, task_id: str | None = None) -> dict[str, object]:
        """Request cancellation of a task or the whole run. Wait for terminal confirmation."""
        fleet.emit("tool", f"cancel_skill · {run_id} / {task_id or 'all'}")
        return fleet.cancel(run_id, task_id).view()

    @tool
    async def wait_for_event(after: int, timeout_s: float = 25) -> dict[str, object]:
        """Wait for a terminal result, environment change or fault. Progress will not wake you."""
        fleet.emit("tool", f"wait_for_event · after {after}")
        update = await fleet.wait_for_event(after, timeout_s)
        return {**update, "world": fleet.summary()}

    @tool
    async def get_snapshot(robot: str, camera: str = "camera_3p") -> Image:
        """Return the current JPEG as MCP image content for visual verification."""
        fleet.emit("tool", f"get_snapshot · {robot} / {camera}")
        return Image(data=fleet.snapshot(robot, camera), format="jpeg")

    if isinstance(fleet.backend, RelayBackend):
        relay = fleet.backend

        @tool
        async def deliver_parcel(destination: str) -> dict[str, object]:
            """Deliver the single parcel to a station ID from get_world_state. Routes use live reach."""
            fleet.emit("tool", f"deliver_parcel · {destination}")
            run = await relay.deliver(destination)
            return {"run_id": run.id, "cursor": fleet.cursor, "status": run.status}

    return server
