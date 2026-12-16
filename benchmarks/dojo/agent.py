"""Ask one isolated System 2 client for a single open-loop RoboDojo plan."""

import asyncio
import io
import json
import socket
from contextlib import asynccontextmanager
from time import monotonic
from typing import Annotated, Literal

import numpy as np
import uvicorn
from mcp.server.fastmcp import FastMCP, Image
from PIL import Image as PILImage
from PIL import ImageDraw, ImageFont
from pydantic import BaseModel, Field

from benchmarks.clients import MODELS, invoke

PROMPT = """Plan the simulated two-arm manipulation task using only relaylab MCP.
Call observe, then submit one complete sequential plan of 1–32 steps. You get one
initial observation and no feedback during execution. Include any required returns
to origin. Choose the arms and targets yourself. Stop once accepted. No shell,
files, web or other services. If unavailable, stop. Do not claim execution.

Each step has op and arm (left or right). For tap, pick and place include integer
u, v and z_mm. Target the center of the top surface in the ORIGINAL 640×480 head
camera, u rightward from 0 to 639, v downward from 0 to 479. The enlarged grid
labels use those original coordinates. Estimate z_mm as the height of that surface
above the tabletop in millimeters. Account for changes from earlier steps.
Optional integer yaw_deg defaults to 0 with jaws closing along X (image right).
Positive rotation is counterclockwise toward the far edge of the table.
tap performs repeat (1–12) full press-and-release cycles. pick lifts and retains
the object. place releases it on the support, targeting the top of the support.
home needs only op and arm. It opens that gripper and returns that arm to origin."""

CAMERAS = ("cam_head", "cam_left_wrist", "cam_right_wrist")
STATE_FIELDS = {
    f"{arm}_{part}"
    for arm in ("left", "right")
    for part in ("arm_joint_state", "ee_joint_state", "ee_pose")
}


class Step(BaseModel, extra="forbid", strict=True):
    op: Literal["tap", "pick", "place", "home"]
    arm: Literal["left", "right"]
    u: int | None = Field(None, ge=0, le=639)
    v: int | None = Field(None, ge=0, le=479)
    z_mm: int | None = Field(None, ge=0, le=300)
    yaw_deg: int = Field(0, ge=-180, le=180)
    repeat: int = Field(1, ge=1, le=12)


def _validate(steps: list[Step]) -> list[dict]:
    plan = []
    held = set()
    for step in steps:
        if step.op != "tap" and step.repeat != 1:
            raise ValueError("Only tap may repeat")
        if step.op == "home":
            held.discard(step.arm)
            plan.append({"op": step.op, "arm": step.arm})
            continue
        if None in (step.u, step.v, step.z_mm):
            raise ValueError("tap, pick and place require u, v and z_mm")
        if step.op == "place":
            if step.arm not in held:
                raise ValueError("place requires a preceding pick with the same arm")
            held.remove(step.arm)
        elif step.arm in held:
            raise ValueError("tap and pick require an empty gripper")
        elif step.op == "pick":
            held.add(step.arm)
        plan.append(step.model_dump(exclude=set() if step.op == "tap" else {"repeat"}))
    return plan


def _grid(head: PILImage.Image) -> PILImage.Image:
    # Label in original pixel units. Always include the unobscured frame too.
    image = PILImage.new("RGB", (1360, 1016), "#15202a")
    image.paste(head.resize((1280, 960)), (40, 28))
    draw = ImageDraw.Draw(image, "RGBA")
    font = ImageFont.load_default(size=16)
    for u in range(0, 640, 20):
        x = 40 + u * 2
        draw.line((x, 28, x, 987), fill=(255, 255, 255, 105))
        for y in (14, 1002):
            draw.text((x, y), str(u), fill="white", font=font, anchor="mm")
    for v in range(0, 480, 20):
        y = 28 + v * 2
        draw.line((40, y, 1319, y), fill=(255, 255, 255, 105))
        for x in (20, 1340):
            draw.text((x, y), str(v), fill="white", font=font, anchor="mm")
    return image


def _image(rgb: PILImage.Image) -> Image:
    buf = io.BytesIO()
    rgb.save(buf, "PNG")
    return Image(data=buf.getvalue(), format="png")


def _observation(obs: dict) -> list:
    state = {
        key: np.asarray(value).tolist()
        for key, value in obs["state"].items()
        if key in STATE_FIELDS
    }
    content = [
        json.dumps(
            {
                "instruction": obs["instruction"],
                "detailed_instruction": obs.get("extra_info", {}).get("detailed_instruction"),
                "state": state,
            },
            allow_nan=False,
        )
    ]
    for name in CAMERAS:
        rgb = PILImage.fromarray(obs["vision"][name]["color"])
        if rgb.mode != "RGB" or (name == "cam_head" and rgb.size != (640, 480)):
            raise ValueError(f"Invalid camera format for {name}")
        content.extend([name, _image(rgb)])
        if name == "cam_head":
            content.extend(["cam_head enlarged with original u,v grid", _image(_grid(rgb))])
    return content


@asynccontextmanager
async def _endpoint(mcp: FastMCP):
    app = mcp.streamable_http_app()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        server = uvicorn.Server(uvicorn.Config(app, log_level="error", timeout_graceful_shutdown=2))
        task = asyncio.create_task(server.serve(sockets=[sock]))
        try:
            async with asyncio.timeout(10):
                while not server.started:
                    if task.done():
                        await task
                        raise RuntimeError("MCP startup failed")
                    await asyncio.sleep(0.01)
            yield f"http://127.0.0.1:{sock.getsockname()[1]}/mcp"
        finally:
            server.should_exit = True
            await task


async def decide(
    agent: str, obs: dict, limit_s: float = 83, *, model: str | None = None, effort: str = "medium"
) -> dict:
    """Expose only this observation and a write-once plan. Keep no model transcript."""
    model = model or MODELS[agent]
    calls = []
    plan = []
    mcp = FastMCP("relaylab", stateless_http=True, json_response=True)

    @mcp.tool(structured_output=False)
    async def observe() -> list:
        """Read the task, robot state and three RGB cameras at the initial time."""
        content = _observation(obs)
        calls.append("observe")
        return content

    @mcp.tool()
    async def submit(steps: Annotated[list[Step], Field(min_length=1, max_length=32)]) -> str:
        """Submit a single sequence of tap, pick, place or home steps after observe."""
        calls.append("submit")
        if "observe" not in calls or plan:
            raise ValueError("Observe first and submit only one accepted plan")
        plan.extend(_validate(steps))
        return "Plan accepted. Stop."

    started = monotonic()
    try:
        async with _endpoint(mcp) as url:
            result = await invoke(agent, model, url, PROMPT, limit_s, effort=effort)
    except (OSError, TimeoutError, RuntimeError) as exc:
        result = {"error": type(exc).__name__}
    error = result.get("error")
    if not error and result.get("exit") != 0:
        error = f"CLI exited with {result.get('exit')}"
    if not error and not plan:
        error = "No accepted plan"
    return {
        "agent": agent,
        "model": model,
        "effort": effort,
        "plan": [] if error else plan,
        "elapsed_s": monotonic() - started,
        "calls": calls,
        "usage": result.get("usage", {}),
        **({"error": error} if error else {}),
    }
