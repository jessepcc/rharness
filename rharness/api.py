"""Local operator console. The API, WebSocket and MCP server share one Fleet."""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import Field
from starlette.middleware.trustedhost import TrustedHostMiddleware

from .contracts import Contract, Mode, Plan
from .fleet import Fleet
from .interactive import InteractiveBackend
from .mcp_server import Control, create_mcp
from .relay import RelayBackend
from .sim import ARM, SimBackend


class TargetInput(Contract):
    destination: str


class PadInput(Contract):
    station: str
    blocked: bool


class ShuffleInput(Contract):
    seed: int | None = Field(default=None, ge=0, lt=2**31)


class ModeInput(Contract):
    mode: Mode


class RecordInput(Contract):
    enabled: bool


class LeaderInput(Contract):
    dx: float = Field(default=0, ge=-0.05, le=0.05)
    dy: float = Field(default=0, ge=-0.05, le=0.05)
    grip: bool | None = None


def _same_origin(request: Request | WebSocket) -> bool:
    origin = request.headers.get("origin")
    if origin is None:
        return True
    scheme = {"ws": "http", "wss": "https"}.get(request.url.scheme, request.url.scheme)
    return origin == f"{scheme}://{request.headers.get('host')}"


def create_app(
    fleet: Fleet, web_root: Path | None = None, *, mcp_control: Control = "all"
) -> FastAPI:
    mcp = create_mcp(fleet, control=mcp_control)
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

    if isinstance(fleet.backend, InteractiveBackend):
        # No alternate control routes, restore/reset, or operator telemetry for this condition.
        from .interaction_api import install_ingress

        install_ingress(app, fleet.backend.sensors)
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

    if isinstance(fleet.backend, RelayBackend):
        relay = fleet.backend

        @app.post("/api/relay/target")
        async def target(body: TargetInput):
            await relay.target(body.destination)
            return relay.telemetry()["relay"]

        @app.post("/api/relay/pad")
        async def pad(body: PadInput):
            await relay.pad(body.station, body.blocked)
            return relay.telemetry()["relay"]

        @app.post("/api/relay/shuffle")
        async def shuffle(body: ShuffleInput):
            await relay.shuffle(body.seed)
            return relay.telemetry()["relay"]

    @app.post("/api/demo")
    async def demo():
        if isinstance(fleet.backend, RelayBackend):
            return (await fleet.backend.deliver()).view()
        if controls.locked() or any(r.status == "running" for r in fleet.runs.values()):
            raise ValueError("Finish the current mission first")
        async with controls:
            if isinstance(fleet.backend, SimBackend):
                if fleet.resources()[0]:
                    raise ValueError("Cannot reset an occupied scene")
                fleet.resetting = True
                try:
                    await fleet.backend.reset()
                finally:
                    fleet.resetting = False
            from .apartment import DEMO

            return fleet.dispatch(DEMO).view()

    @app.post("/api/runs/{run_id}/tasks/{task_id}/cancel")
    async def cancel_task(run_id: str, task_id: str):
        return fleet.cancel(run_id, task_id).view()

    @app.post("/api/runs/{run_id}/cancel")
    async def cancel_run(run_id: str):
        return fleet.cancel(run_id).view()

    def simulation(robot: str) -> SimBackend:
        if not isinstance(fleet.backend, SimBackend) or robot != ARM:
            raise HTTPException(404, "Only available for the simulated arm")
        if robot in fleet.quarantine:
            raise ValueError("Arm is quarantined")
        return fleet.backend

    def update_recording(sim: SimBackend) -> None:
        r = fleet.robots[ARM]
        r.recording, r.samples = sim.recording, len(sim.samples)
        fleet.changed()

    @app.post("/api/robots/{robot}/mode")
    async def mode(robot: str, body: ModeInput):
        async with controls:
            sim = simulation(robot)
            if fleet.resources()[1].get("desk") not in (None, robot):
                raise ValueError("Desk occupied by another robot")
            sim.mode(body.mode)
            update_recording(sim)
            fleet.emit("mode", f"{robot} · {body.mode}", wake=True)
            return {"mode": body.mode}

    @app.post("/api/robots/{robot}/leader")
    async def leader(robot: str, body: LeaderInput):
        async with controls:
            sim = simulation(robot)
            await sim.leader(body.dx, body.dy, body.grip)
            update_recording(sim)
            return {"samples": len(sim.samples)}

    @app.post("/api/robots/{robot}/record")
    async def record(robot: str, body: RecordInput):
        async with controls:
            sim = simulation(robot)
            sim.record(body.enabled)
            update_recording(sim)
            return {"recording": sim.recording}

    @app.get("/api/robots/{robot}/recording")
    async def recording(robot: str):
        return JSONResponse(
            {"robot": robot, "samples": simulation(robot).samples},
            headers={"Content-Disposition": 'attachment; filename="demonstration.json"'},
        )

    @app.post("/api/robots/{robot}/fault")
    async def fault(robot: str):
        simulation(robot).fault(robot)
        fleet.emit("safety", f"Fault injected · {robot}", wake=True)
        return {"robot": robot}

    app.router.routes.extend(transport.routes)
    if web_root is None:
        package_web = Path(__file__).resolve().parent / "web" / "dist"
        checkout_web = Path(__file__).resolve().parents[1] / "web" / "dist"
        web_root = package_web if package_web.is_dir() else checkout_web
    if web_root.is_dir():
        app.mount("/", StaticFiles(directory=web_root, html=True))
    return app
