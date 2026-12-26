"""Local operator console. The API, WebSocket and MCP server share one Fleet."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

from .contracts import Contract, Plan
from .fleet import Fleet
from .mcp_server import create_mcp
from .sensors import MAX_JPEG_BYTES

FROM_CONSOLE = "Cancelled by a person at the console"


class ReadingIn(Contract):
    value: float
    captured_at: float | None = None


def _same_origin(request: Request | WebSocket) -> bool:
    origin = request.headers.get("origin")
    if origin is None:
        return True
    scheme = {"ws": "http", "wss": "https"}.get(request.url.scheme, request.url.scheme)
    return origin == f"{scheme}://{request.headers.get('host')}"


def _jpeg(data: bytes) -> Response:
    return Response(data, media_type="image/jpeg", headers={"Cache-Control": "no-store"})


def mjpeg(
    fleet: Fleet, frame: Callable[[], Awaitable[bytes]], period_s: float
) -> StreamingResponse:
    """Stream frames for as long as someone watches. Nothing renders without a viewer."""

    async def frames():
        while not fleet.closing:
            try:
                jpeg = await frame()
            except ValueError:  # Not available yet, or offline for now.
                await asyncio.sleep(0.5)
                continue
            head = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n"
            yield head.encode() + jpeg + b"\r\n"
            await asyncio.sleep(period_s)

    return StreamingResponse(
        frames(),
        media_type="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store"},
    )


def create_app(fleet: Fleet, web_root: Path | None = None) -> FastAPI:
    mcp = create_mcp(fleet)
    transport = mcp.streamable_http_app()
    controls = asyncio.Lock()

    @asynccontextmanager
    async def lifespan(app):
        await fleet.start()
        try:
            async with mcp.session_manager.run():
                yield
        finally:
            await fleet.close()

    app = FastAPI(title="rharness", lifespan=lifespan)
    app.add_middleware(
        TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1", "testserver"]
    )

    @app.middleware("http")
    async def local_console(request: Request, call_next):
        if not _same_origin(request):
            return JSONResponse({"detail": "Cross-origin access denied"}, status_code=403)
        return await call_next(request)

    @app.exception_handler(ValueError)
    async def invalid(request, exc):
        return JSONResponse({"detail": str(exc)}, status_code=409)

    @app.get("/api/state")
    async def state():
        return fleet.state()

    @app.websocket("/ws")
    async def telemetry(ws: WebSocket):
        if not _same_origin(ws):
            await ws.close(code=1008)
            return
        await ws.accept()
        try:
            while not fleet.closing:
                revision = fleet.revision
                await ws.send_json(fleet.state())
                # Send at most 10 snapshots/s. Periodic idle snapshots also detect lost clients.
                try:
                    async with asyncio.timeout(1):
                        await fleet.wait_for_update(revision)
                except TimeoutError:
                    pass
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, OSError):
            return

    @app.get("/api/cameras/{robot}/{camera}/snapshot.jpg")
    async def snapshot(robot: str, camera: str):
        return _jpeg(await fleet.capture(robot, camera))

    @app.get("/api/cameras/{robot}/{camera}/stream")
    async def video(robot: str, camera: str):
        if robot not in fleet.robots or camera not in fleet.robots[robot].manifest.cameras:
            raise HTTPException(404)
        return mjpeg(fleet, lambda: fleet.capture(robot, camera), 0.2)

    def writable(sensor: str) -> None:
        try:
            source = fleet.sensors.read(sensor).source
        except ValueError:
            raise HTTPException(404, "Unknown sensor source") from None
        if source.provenance == "simulated":
            raise HTTPException(409, "This sensor belongs to the simulator")

    @app.put("/api/sensors/{sensor}/reading", status_code=204)
    async def put_reading(sensor: str, body: ReadingIn):
        writable(sensor)
        fleet.sensors.put(sensor, body.value, body.captured_at)

    @app.put("/api/sensors/{sensor}/frame", status_code=204)
    async def put_frame(sensor: str, request: Request, captured_at: float | None = None):
        writable(sensor)
        body = bytearray()
        async for chunk in request.stream():
            body += chunk
            if len(body) > MAX_JPEG_BYTES:
                raise HTTPException(413, "Send one JPEG of at most 1 MiB")
        fleet.sensors.put_frame(sensor, bytes(body), captured_at)

    @app.get("/api/sensors/{sensor}/snapshot.jpg")
    async def sensor_image(sensor: str):
        jpeg = fleet.sensors.read(sensor).jpeg
        if jpeg is None:
            raise HTTPException(404, "No fresh frame")
        return _jpeg(jpeg)

    @app.get("/api/runs/{run_id}/tasks/{task_id}/image.jpg")
    async def result_image(run_id: str, task_id: str):
        run = fleet.runs.get(run_id)
        job = run.jobs.get(task_id) if run else None
        if not job or not job.image:
            raise HTTPException(404)
        return _jpeg(job.image)

    @app.post("/api/plans")
    async def dispatch(plan: Plan):
        return fleet.dispatch(plan).view()

    @app.post("/api/robots/{robot}/quarantine/clear")
    async def clear_quarantine(robot: str):
        fleet.clear_quarantine(robot)
        return {"robot": robot, "quarantine": fleet.quarantine}

    @app.post("/api/robots/{robot}/zones/release")
    async def release_zones(robot: str):
        fleet.release_zones(robot)
        return {"robot": robot}

    @app.post("/api/runs/{run_id}/tasks/{task_id}/cancel")
    async def cancel_task(run_id: str, task_id: str):
        return fleet.cancel(run_id, task_id, reason=FROM_CONSOLE).view()

    @app.post("/api/runs/{run_id}/cancel")
    async def cancel_run(run_id: str):
        return fleet.cancel(run_id, reason=FROM_CONSOLE).view()

    if install_routes := getattr(fleet.backend, "install_routes", None):
        install_routes(app, fleet, controls)

    app.router.routes.extend(transport.routes)
    if web_root is None:
        package_web = Path(__file__).resolve().parent / "web" / "dist"
        checkout_web = Path(__file__).resolve().parents[1] / "web" / "dist"
        web_root = package_web if package_web.is_dir() else checkout_web
    if web_root.is_dir():
        app.mount("/", StaticFiles(directory=web_root, html=True))
    return app
