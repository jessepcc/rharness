"""One isolated CLI per episode, with fresh views after each simulator skill."""

import asyncio
import hashlib
import io
import json
from pathlib import Path
from time import monotonic
from typing import Annotated, Any, Protocol

from mcp.server.fastmcp import FastMCP
from pydantic import Field

from benchmarks.clients import MODELS, invoke
from benchmarks.server import serve_mcp

from .actions import Step, validate
from .agent import STEP_GUIDE, _observation
from .server import load_obs, publish

MCP_WAIT_S = 25

PROMPT = (
    """Control the simulated two-arm task using only relaylab MCP. Call observe first.
Choose and execute ONE skill per act call, passing the latest revision and a single step.
Each act returns the new robot state and images. If it is still pending call observe
until ready. Never repeat an in-flight action. Study the new views after every step.
Check the grasp, placement and stability visually. If something went wrong, adapt
your next action and recover. An unreachable target means no movement. A successful
motion only confirms the joint positions. grippers_after_pick lists arms commanded
to hold an object, not a sensor reading. If a grasp missed, home opens the gripper
and clears that arm for a new pick. Choose arms, targets and sequence yourself.
Use at most 32 skills. Track commands against command_limit. Return the required arms
to origin. Stop when terminal is true or when done. Use no shell, files, web or other
services. The simulator alone grades the outcome.

"""
    + STEP_GUIDE
)


class Exchange(Protocol):
    async def read(self, revision: int) -> bytes: ...
    async def write(self, revision: int, reply: dict[str, Any]) -> None: ...


class Directory:
    """Same-host exchange. A remote adapter can transfer these exact bytes."""

    def __init__(self, turns: Path) -> None:
        self.turns = turns

    async def read(self, revision: int) -> bytes:
        path = self.turns / f"{revision:02}.npz"
        while True:
            try:
                return path.read_bytes()
            except FileNotFoundError:
                await asyncio.sleep(0.1)

    async def write(self, revision: int, reply: dict[str, Any]) -> None:
        path = self.turns / f"{revision:02}.json"
        if path.exists():
            raise ValueError("This turn already has a decision")
        publish(path, json.dumps(reply).encode())


async def play(
    agent: str,
    exchange: Exchange,
    *,
    model: str | None = None,
    effort: str = "medium",
) -> dict[str, Any]:
    """No client deadline. Never resubmit a step after a slow or interrupted tool call."""
    model = model or MODELS[agent]
    mcp = FastMCP("relaylab", stateless_http=True, json_response=True)
    lock = asyncio.Lock()
    turns: list[dict[str, Any]] = []
    calls: list[str] = []
    pending: asyncio.Task[dict[str, Any]] | None = None
    current: dict[str, Any] | None = None
    seen = False
    started = monotonic()

    def elapsed() -> float:
        return round(monotonic() - started, 3)

    async def advance(reply: dict[str, Any] | None = None) -> dict[str, Any]:
        if reply is not None:
            await exchange.write(len(turns) - 1, reply)
        packet = await exchange.read(len(turns))
        obs = load_obs(io.BytesIO(packet))
        if obs["feedback"]["revision"] != len(turns):
            raise ValueError("Unexpected camera revision")
        turns.append(
            dict(digest=hashlib.sha256(packet).hexdigest(), received_s=elapsed(), **obs["feedback"])
        )
        return obs

    async def views() -> list[Any]:
        nonlocal pending, current, seen
        if pending is not None:
            # Bound only a single MCP response. The underlying action keeps running.
            done, _ = await asyncio.wait({pending}, timeout=MCP_WAIT_S)
            if not done:
                return ["Motion pending. Call observe again. Do not send another action."]
            current = pending.result()
            pending = None
        assert current is not None
        content: list[Any] = [json.dumps(current["feedback"]), *_observation(current)]
        turns[-1].setdefault("shown_s", elapsed())
        seen = True
        return content

    @mcp.tool(structured_output=False)
    async def observe() -> list[Any]:
        """Get the current revision, motion receipt, arm state and three RGB views."""
        async with lock:
            calls.append("observe")
            return await views()

    @mcp.tool(structured_output=False)
    async def act(revision: Annotated[int, Field(strict=True, ge=0)], step: Step) -> list[Any]:
        """Execute one skill on the current revision. Inspect the returned images or poll observe."""
        nonlocal pending, seen
        async with lock:
            calls.append("act")
            if not seen or pending is not None or revision != len(turns) - 1:
                raise ValueError("Observe the latest revision first")
            turn = turns[-1]
            if turn["terminal"]:
                raise ValueError("Episode ended. Stop.")
            command = validate([step], turn["grippers_after_pick"])[0]
            turn.update(step=command, sent_s=elapsed())
            seen = False
            reply = dict(revision=revision, digest=turn["digest"], step=command)
            pending = asyncio.create_task(advance(reply))
            return await views()

    current = await advance()
    started = monotonic()
    turns[0]["received_s"] = 0
    try:
        async with serve_mcp(mcp) as url:
            try:
                result = await invoke(agent, model, url, PROMPT, None, effort=effort)
            except (OSError, RuntimeError) as exc:
                result = {"error": type(exc).__name__}
        if pending is not None:
            await pending
        if not turns[-1]["terminal"]:
            revision = len(turns) - 1
            await exchange.write(
                revision, dict(revision=revision, digest=turns[-1]["digest"], step=None)
            )
    finally:
        if pending is not None and not pending.done():
            pending.cancel()
            await asyncio.gather(pending, return_exceptions=True)
    error = result.get("error")
    if not error and result.get("exit") != 0:
        error = f"CLI exited with {result.get('exit')}"
    if not error and len(turns) < 2:
        error = "No action"
    return dict(
        agent=agent,
        model=model,
        effort=effort,
        mode="closed-loop",
        elapsed_s=elapsed(),
        calls=calls,
        turns=turns,
        usage=result.get("usage", {}),
        **({"error": error} if error else {}),
    )
