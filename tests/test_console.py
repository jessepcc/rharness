"""Black-box tests over loopback with the actual simulator, WebSocket and MCP client."""

import asyncio
import io
import json
import signal
import socket
import sys
from pathlib import Path

import httpx
import pytest
import uvicorn
import websockets
from apartment_plan import DEMO
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image
from relay_route import plan_for

from rharness.api import create_app
from rharness.fleet import Fleet
from rharness.relay import RelayBackend
from rharness.sim import ARM, VACUUM, SimBackend


@pytest.fixture
async def console(request):
    backend = (
        RelayBackend(seed=7, speed=5)
        if getattr(request, "param", None) == "relay"
        else SimBackend(speed=7)
    )
    fleet = Fleet(backend)
    app = create_app(fleet)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        url = f"http://127.0.0.1:{sock.getsockname()[1]}"
        server = uvicorn.Server(uvicorn.Config(app, log_level="error", timeout_graceful_shutdown=2))
        task = asyncio.create_task(server.serve(sockets=[sock]))
        try:
            async with asyncio.timeout(30):
                while not server.started:
                    assert not task.done(), "server failed to start"
                    await asyncio.sleep(0.02)
            async with httpx.AsyncClient(base_url=url, trust_env=False, timeout=20) as client:
                yield client, url
        finally:
            server.should_exit = True
            await asyncio.wait_for(task, timeout=10)


async def start_demo(client, **kwargs):
    return await client.post("/api/plans", json=DEMO.model_dump(mode="json"), **kwargs)


async def start_delivery(client):
    relay = (await client.get("/api/state")).json()["relay"]
    return await client.post("/api/plans", json=plan_for(relay))


async def until_done(client, run_id):
    async with asyncio.timeout(30):
        while True:
            response = (await client.get("/api/state")).json()
            run = next(run for run in response["runs"] if run["id"] == run_id)
            if run["status"] != "running":
                return run
            await asyncio.sleep(0.05)


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX interrupt handling")
async def test_cli_shutdown_and_restart_with_live_camera(unused_tcp_port):
    url = f"http://127.0.0.1:{unused_tcp_port}"
    for _ in range(2):
        process = await asyncio.create_subprocess_exec(
            sys.executable,
            "-m",
            "rharness",
            "--port",
            str(unused_tcp_port),
            stderr=asyncio.subprocess.PIPE,
        )
        try:
            async with httpx.AsyncClient(base_url=url, trust_env=False) as client:
                async with asyncio.timeout(30):
                    while True:
                        if process.returncode is not None:
                            pytest.fail((await process.stderr.read()).decode())
                        try:
                            state = (await client.get("/api/state")).raise_for_status().json()
                            break
                        except httpx.ConnectError:
                            await asyncio.sleep(0.05)
                async with (
                    client.stream("GET", state["relay"]["camera"]) as stream,
                    websockets.connect(url.replace("http:", "ws:") + "/ws") as ws,
                ):
                    assert json.loads(await ws.recv())["robots"] == state["robots"]
                    chunks = stream.aiter_bytes()
                    assert b"image/jpeg" in await anext(chunks)
                    process.send_signal(signal.SIGINT)
                    _, log = await asyncio.wait_for(process.communicate(), timeout=8)
                    assert process.returncode == 0, log.decode()
                    assert b"Application shutdown complete" in log and b"ERROR" not in log
        finally:
            if process.returncode is None:
                process.kill()
                await process.wait()


async def test_live_dashboard_and_replay(console):
    client, url = console
    attack = await start_demo(client, headers={"Origin": "https://untrusted.example"})
    assert attack.status_code == 403
    assert (await client.post("/api/robots/arm_01/leader", json={"dx": 0.01})).status_code == 409
    assert (await client.post("/api/robots/arm_01/leader", json={"dx": 1})).status_code == 422
    async with websockets.connect(url.replace("http:", "ws:") + "/ws", max_queue=256) as ws:
        state = json.loads(await ws.recv())
        assert [robot["id"] for robot in state["robots"]] == [ARM, VACUUM]
        assert all(r["joints"] for r in state["robots"])
        run = (await start_demo(client)).raise_for_status().json()
        async with asyncio.timeout(8):
            while not (update := json.loads(await ws.recv()))["locks"]:
                pass
        assert update["locks"] == {"desk": ARM, "living_room": VACUUM}
        async with client.stream("GET", f"/api/cameras/{ARM}/camera_3p/stream") as stream:
            frame = await anext(stream.aiter_bytes())
            assert b"Content-Type: image/jpeg" in frame
        result = await until_done(client, run["id"])
        assert result["status"] == "succeeded", result
        for entry in result["tasks"]:
            data = (await client.get(entry["image_uri"])).raise_for_status().content
            assert Image.open(io.BytesIO(data)).size == (512, 320)
    second = (await start_demo(client)).raise_for_status().json()
    await client.post(f"/api/runs/{second['id']}/cancel")
    assert (await until_done(client, second["id"]))["status"] == "cancelled"


async def test_takeover_record_resume_and_failure(console):
    client, _ = console
    arm = f"/api/robots/{ARM}"

    async def command(route, **args):
        return (await client.post(f"{arm}/{route}", json=args)).raise_for_status().json()

    run = (await start_demo(client)).raise_for_status().json()
    await command("mode", mode="teleop")
    await command("record", enabled=True)
    await command("leader", dx=0.01)
    await command("leader", dx=-0.01)
    await command("record", enabled=False)
    samples = (await client.get(f"{arm}/recording")).json()["samples"]
    assert len(samples) == 2 and samples[1]["t"] >= samples[0]["t"] and samples[0]["joints"]
    state = (await client.get("/api/state")).json()
    assert state["robots"][0]["mode"] == "teleop"
    assert state["locks"]["desk"] == ARM
    await command("mode", mode="autonomous")
    verified = await until_done(client, run["id"])
    assert verified["status"] == "succeeded", verified

    run = (await start_demo(client)).raise_for_status().json()
    await command("fault")
    failed = await until_done(client, run["id"])
    assert [job["status"] for job in failed["tasks"]] == ["failed", "succeeded", "blocked"]


async def test_external_mcp_session(console):
    client, url = console
    async with streamable_http_client(url + "/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            tools = {tool.name for tool in (await session.list_tools()).tools}
            assert tools == set((await client.get("/api/state")).json()["agent"]["tools"])
            assert len(tools) == 8

            async def tool(name, **kwargs):
                value = await session.call_tool(name, kwargs)
                assert not value.isError, value.content
                return value

            robots = await tool("list_robots")
            assert ARM in str(robots.content) and VACUUM in str(robots.content)
            image = await tool("get_snapshot", robot=ARM)
            assert image.content[0].type == "image" and image.content[0].mimeType == "image/jpeg"
            state = await tool("get_world_state")
            assert state.structuredContent["locks"] == {}
            invalid = await session.call_tool(
                "dispatch_skill", {"robot": ARM, "skill": "fly", "params": {}}
            )
            assert invalid.isError
            one = (
                await tool("dispatch_skill", robot=ARM, skill="sort_blocks", params={})
            ).structuredContent
            await tool("cancel_skill", run_id=one["run_id"])
            assert (await until_done(client, one["run_id"]))["status"] == "cancelled"
            example = await asyncio.to_thread(Path("tests/fixtures/apartment_plan.json").read_text)
            plan = json.loads(example)
            assert type(DEMO).model_validate(plan) == DEMO
            answer = (await tool("dispatch_plan", plan=plan)).structuredContent
            event = (
                await tool("wait_for_event", after=answer["cursor"], timeout_s=12)
            ).structuredContent
            assert event["events"] and event["cursor"] > answer["cursor"]
            result = await until_done(client, answer["run_id"])
            assert result["status"] == "succeeded", result


async def test_simulated_policy_swap_and_incomplete_result():
    from rharness.sim import MANIFESTS, Policy

    def observe_only(scene, skill, params):
        assert skill == "sort_blocks" and params == {}
        assert scene.observe(ARM)[1]
        yield 0.4, "Awaiting verification"

    manifest = MANIFESTS[ARM].model_copy(update={"policy": "Inspection only"})
    backend = SimBackend(policies=(Policy(manifest, observe_only),))
    fleet = Fleet(backend)
    await fleet.start()
    try:
        backend.mode("teleop")
        backend.mode("autonomous")
        assert fleet.robots[ARM].manifest.policy == "Inspection only"
        run = fleet.dispatch(type(DEMO)(goal="Test override", tasks=[DEMO.tasks[0]]))
        async with asyncio.timeout(5):
            while run.status == "running":
                await fleet.wait_for_update(fleet.revision)
        assert run.status == "failed"
        assert "without a verified completion" in run.jobs["desk_cleared"].message
    finally:
        await fleet.close()


@pytest.mark.parametrize("console", ["relay"], indirect=True)
async def test_relay_round_trip_and_live_mcp_plan(console):
    client, url = console

    async def relay():
        return (await client.get("/api/state")).raise_for_status().json()["relay"]

    initial = await relay()
    assert "route" not in initial
    src = initial["parcel"]["at"]
    first_plan = plan_for(initial)
    pad = first_plan["tasks"][0]["params"]["target"]
    async with client.stream("GET", initial["camera"]) as stream:
        assert b"Content-Type: image/jpeg" in await anext(stream.aiter_bytes())
    assert (await client.post("/api/demo")).status_code in (404, 405)
    async with websockets.connect(url.replace("http:", "ws:") + "/ws", max_queue=256) as ws:
        assert json.loads(await ws.recv())["relay"] == initial
        run = (await start_delivery(client)).raise_for_status().json()
        first, second = run["tasks"]
        assert first["status"] == "running" and second["status"] == "queued"
        assert second["depends_on"] == [first["id"]]
        assert (await client.post("/api/relay/shuffle", json={})).status_code == 409
        assert (
            await client.post("/api/relay/target", json={"destination": src})
        ).status_code == 409
        assert (await start_delivery(client)).status_code == 409
        async with asyncio.timeout(15):
            while True:
                state = json.loads(await ws.recv())
                if not state["runs"]:
                    continue
                a, b = state["runs"][-1]["tasks"]
                if b["status"] == "running":
                    assert a["status"] == "succeeded"
                    assert state["locks"] == {"parcel": b["robot"], "workbench": b["robot"]}
                    break
        result = await until_done(client, run["id"])
        assert result["status"] == "succeeded", result
        images = [(await client.get(j["image_uri"])).content for j in result["tasks"]]
        assert Image.open(io.BytesIO(images[0])).size == (960, 540) and images[0] != images[1]
    end = await relay()
    assert end["verified"] and end["parcel"]["at"] == initial["destination"]
    assert (await start_delivery(client)).status_code == 409
    assert (await client.post("/api/relay/pad", json={"station": pad, "blocked": True})).is_success
    # The agent chooses the return trip itself and the harness only validates it.
    await client.post("/api/relay/target", json={"destination": src})
    back = plan_for(await relay())
    assert back["tasks"][0]["robot"] == first_plan["tasks"][-1]["robot"]
    assert back["tasks"][0]["params"]["target"] != pad
    async with streamable_http_client(url + "/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            names = {tool.name for tool in (await session.list_tools()).tools}
            assert "deliver_parcel" not in names and "dispatch_plan" in names
            world = (await session.call_tool("get_world_state", {})).structuredContent
            assert world["relay"]["parcel"] == end["parcel"] and "route" not in world["relay"]
            answer = (await session.call_tool("dispatch_plan", {"plan": back})).structuredContent
            cursor = answer["cursor"]
            async with asyncio.timeout(30):
                while True:
                    event = await session.call_tool(
                        "wait_for_event", {"after": cursor, "timeout_s": 12}
                    )
                    update = event.structuredContent
                    assert update["events"] and update["cursor"] > cursor
                    cursor = update["cursor"]
                    returned = next(
                        r for r in update["world"]["runs"] if r["id"] == answer["run_id"]
                    )
                    if returned["status"] != "running":
                        break
            assert update["world"]["relay"]["verified"]
            assert returned["status"] == "succeeded", returned
            assert (await relay())["parcel"]["at"] == src


@pytest.mark.parametrize("console", ["relay"], indirect=True)
async def test_relay_configuration_and_cancellation(console):
    client, _ = console
    original = (await client.get("/api/state")).json()["relay"]
    pads = [s["id"] for s in original["stations"] if len(s["reachable_by"]) > 1]
    for station in pads:
        response = await client.post("/api/relay/pad", json={"station": station, "blocked": True})
        assert response.is_success
    assert (
        await client.post("/api/relay/target", json={"destination": pads[0]})
    ).status_code == 409
    assert (
        await client.post("/api/relay/pad", json={"station": "unknown", "blocked": False})
    ).status_code == 409
    fresh = (await client.post("/api/relay/shuffle", json={"seed": 19})).raise_for_status().json()
    assert fresh["seed"] == 19 and fresh["stations"] != original["stations"]
    restored = (
        (await client.post("/api/relay/shuffle", json={"seed": original["seed"]}))
        .raise_for_status()
        .json()
    )
    assert restored == original
    run = (await start_delivery(client)).raise_for_status().json()
    first, second = run["tasks"]
    await client.post(f"/api/runs/{run['id']}/tasks/{first['id']}/cancel")
    done = await until_done(client, run["id"])
    assert [j["status"] for j in done["tasks"]] == ["cancelled", "blocked"]
    assert not (await client.get("/api/state")).json()["relay"]["verified"]
    await client.post("/api/relay/shuffle", json={"seed": original["seed"]})
    short = (
        (await client.post("/api/relay/target", json={"destination": pads[0]}))
        .raise_for_status()
        .json()
    )
    assert short["run_id"] is None and plan_for(short)["tasks"][0]["params"]["target"] == pads[0]
    assert (
        await client.post("/api/relay/pad", json={"station": pads[0], "blocked": True})
    ).status_code == 409


async def test_sim_reset_quarantine_clear_and_dispatch_skill_wait(console):
    client, url = console
    assert (await client.post("/api/sim/reset")).json() == {"status": "reset"}
    assert (await client.post(f"/api/robots/{ARM}/quarantine/clear")).status_code == 409

    # Reject reset while a mission is active; cancelling mid-sort leaves arm occupying desk.
    run = (await start_demo(client)).raise_for_status().json()
    assert (await client.post("/api/sim/reset")).status_code == 409
    await client.post(f"/api/runs/{run['id']}/cancel")
    await until_done(client, run["id"])
    assert (await client.post("/api/sim/reset")).json() == {"status": "reset"}

    async with streamable_http_client(url + "/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            names = {tool.name for tool in (await session.list_tools()).tools}
            assert "clear_quarantine" not in names
            result = await session.call_tool(
                "dispatch_skill",
                {
                    "robot": VACUUM,
                    "skill": "vacuum_room",
                    "params": {"room": "living_room"},
                    "wait": True,
                },
            )
            assert not result.isError, result.content
            body = result.structuredContent
            assert body["status"] == "succeeded"
            assert body["world"]["locks"] == {}

    # Operator clears an idle quarantine over HTTP (200).
    fleet = Fleet(SimBackend(speed=10))
    app = create_app(fleet)
    async with app.router.lifespan_context(app):
        fleet.quarantine[ARM] = ("desk",)
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url="http://127.0.0.1"
        ) as local:
            cleared = await local.post(f"/api/robots/{ARM}/quarantine/clear")
            assert cleared.status_code == 200
            assert cleared.json()["quarantine"] == {}
