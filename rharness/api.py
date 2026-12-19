"""Local operator console. The API, WebSocket and MCP server share one Fleet."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from starlette.middleware.trustedhost import TrustedHostMiddleware

from .contracts import Plan
from .fleet import Fleet
from .mcp_server import create_mcp


def _same_origin(request: Request | WebSocket) -> bool:
    origin = request.headers.get("origin")
    if origin is None:
        return True
    scheme = {"ws": "http", "wss": "https"}.get(request.url.scheme, request.url.scheme)
    return origin == f"{scheme}://{request.headers.get('host')}"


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

    install_routes = getattr(fleet.backend, "install_routes", None)
    if not getattr(fleet.backend, "console_ui", True):
        # No alternate control routes, restore/reset, or operator telemetry for this condition.
        if install_routes is not None:
            install_routes(app, fleet, controls)
        app.router.routes.extend(transport.routes)
        return app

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
                    async with asyncio.timeout(5):
                        await fleet.wait_for_update(revision)
                except TimeoutError:
                    pass
                await asyncio.sleep(0.1)
        except (WebSocketDisconnect, OSError):
            return

    @app.get("/api/cameras/{robot}/{camera}/snapshot.jpg")
    async def snapshot(robot: str, camera: str):
        return Response(
            fleet.snapshot(robot, camera),
            media_type="image/jpeg",
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/api/cameras/{robot}/{camera}/stream")
    async def video(robot: str, camera: str):
        if robot not in fleet.robots or camera not in fleet.robots[robot].manifest.cameras:
            raise HTTPException(404)

        async def frames():
            while not fleet.closing:
                try:
                    jpeg = fleet.snapshot(robot, camera)
                except ValueError:
                    await asyncio.sleep(0.5)
                    continue
                yield (
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpeg)).encode()
                    + b"\r\n\r\n"
                    + jpeg
                    + b"\r\n"
                )
                await asyncio.sleep(0.14)

        return StreamingResponse(
            frames(),
            media_type="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store"},
        )

    @app.get("/api/runs/{run_id}/tasks/{task_id}/image.jpg")
    async def result_image(run_id: str, task_id: str):
        run = fleet.runs.get(run_id)
        job = run.jobs.get(task_id) if run else None
        if not job or not job.image:
            raise HTTPException(404)
        return Response(job.image, media_type="image/jpeg")

    @app.post("/api/plans")
    async def dispatch(plan: Plan):
        return fleet.dispatch(plan).view()

    @app.post("/api/robots/{robot}/quarantine/clear")
    async def clear_quarantine(robot: str):
        fleet.clear_quarantine(robot)
        return {"robot": robot, "quarantine": fleet.quarantine}

    @app.post("/api/runs/{run_id}/tasks/{task_id}/cancel")
    async def cancel_task(run_id: str, task_id: str):
        return fleet.cancel(run_id, task_id).view()

    @app.post("/api/runs/{run_id}/cancel")
    async def cancel_run(run_id: str):
        return fleet.cancel(run_id).view()

    if install_routes is not None:
        install_routes(app, fleet, controls)

    app.router.routes.extend(transport.routes)
    if web_root is None:
        package_web = Path(__file__).resolve().parent / "web" / "dist"
        checkout_web = Path(__file__).resolve().parents[1] / "web" / "dist"
        web_root = package_web if package_web.is_dir() else checkout_web
    if web_root.is_dir():
        app.mount("/", StaticFiles(directory=web_root, html=True))
    return app
