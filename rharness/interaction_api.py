"""Opt-in MCP interaction and trusted, local sensor ingress."""

import asyncio

from fastapi import FastAPI, HTTPException, Request
from mcp.server.fastmcp import FastMCP, Image
from mcp.types import CallToolResult, TextContent
from pydantic import StrictInt, ValidationError

from .fleet import Fleet
from .interactive import InteractiveBackend, run_summary
from .sensors import MAX_JPEG_BYTES, SensorStore, WifiOccupancy


def interaction_mcp(fleet: Fleet, backend: InteractiveBackend) -> FastMCP:
    server = FastMCP(
        "rharness",
        stateless_http=True,
        json_response=True,
        instructions=(
            "Observe capabilities and revision. Issue one absolute action, inspect measured "
            "feedback and replan. A succeeded chunk can stop short. No task score is exposed."
        ),
    )

    @server.tool()
    async def observe() -> dict[str, object]:
        """Read robot schemas, poses, desk rules, sensors, last run and next motion revision."""
        return backend.observation()

    @server.tool()
    async def act(revision: StrictInt, robot: str, skill: str, params: dict) -> dict[str, object]:
        """Execute one advertised operation. Check status, feedback.reached and observation."""
        return await backend.act(revision, robot, skill, params)

    @server.tool()
    async def cancel_skill(run_id: str) -> dict[str, object]:
        """Request a stop for the observed run. Observe until terminal before replanning."""
        return run_summary(fleet.cancel(run_id))

    @server.tool()
    async def get_snapshot(robot: str) -> Image:
        """Capture a current JPEG from a simulated robot camera."""
        return Image(data=await backend.capture(robot), format="jpeg")

    @server.tool()
    async def read_sensor(source_id: str) -> CallToolResult:
        """Read independent source metadata, with image content only for a fresh camera."""
        sample = backend.sensors.observe(source_id)
        content = [TextContent(type="text", text=sample.metadata.model_dump_json())]
        if sample.jpeg:
            content.append(Image(data=sample.jpeg, format="jpeg").to_image_content())
        return CallToolResult(
            content=content, structuredContent=sample.metadata.model_dump(mode="json")
        )

    fleet.tools = ["observe", "act", "cancel_skill", "get_snapshot", "read_sensor"]
    return server


async def _body(request: Request, media_type: str, limit: int) -> bytes:
    if request.headers.get("content-type", "").partition(";")[0].strip().lower() != media_type:
        raise HTTPException(415, f"Expected {media_type}")
    data = bytearray()
    async for chunk in request.stream():
        if len(data) + len(chunk) > limit:
            raise HTTPException(413, "Sensor sample too large")
        data.extend(chunk)
    return bytes(data)


def install_ingress(app: FastAPI, sensors: SensorStore) -> None:
    @app.put("/sensors/{source_id}/jpeg")
    async def frame(source_id: str, captured_at: float, request: Request):
        body = await _body(request, "image/jpeg", MAX_JPEG_BYTES)
        sample = await asyncio.to_thread(sensors.put_camera, source_id, captured_at, body)
        return sample.metadata

    @app.put("/sensors/{source_id}/occupancy")
    async def occupancy(source_id: str, captured_at: float, request: Request):
        body = await _body(request, "application/json", 1024)
        try:
            reading = WifiOccupancy.model_validate_json(body)
        except ValidationError as exc:
            raise HTTPException(422, "Invalid Wi-Fi occupancy sample") from exc
        return sensors.put_wifi(source_id, captured_at, reading).metadata
