"""Black-box tests over loopback with the actual simulator, WebSocket and MCP client."""

import asyncio
import io
import json
import socket
from pathlib import Path

import httpx
import pytest
import uvicorn
import websockets
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image

from rharness.api import create_app
from rharness.demo import DEMO
from rharness.fleet import Fleet
from rharness.sim import ARM, VACUUM, SimBackend


@pytest.fixture
async def console():
    fleet = Fleet(SimBackend(speed=7))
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
            async with httpx.AsyncClient(base_url=url, trust_env=False) as client:
                yield client, url
        finally:
            server.should_exit = True
            await asyncio.wait_for(task, timeout=10)


async def until_done(client, run_id):
    async with asyncio.timeout(30):
        while True:
            response = (await client.get("/api/state")).json()
            run = next(run for run in response["runs"] if run["id"] == run_id)
            if run["status"] != "running":
                return run
            await asyncio.sleep(0.05)


async def test_live_dashboard_and_replay(console):
    client, url = console
    attack = await client.post("/api/demo", headers={"Origin": "https://untrusted.example"})
    assert attack.status_code == 403
    assert (await client.post("/api/robots/arm_01/leader", json={"dx": 0.01})).status_code == 409
    assert (await client.post("/api/robots/arm_01/leader", json={"dx": 1})).status_code == 422
    async with websockets.connect(url.replace("http:", "ws:") + "/ws", max_queue=256) as ws:
        state = json.loads(await ws.recv())
        assert [robot["id"] for robot in state["robots"]] == [ARM, VACUUM]
        assert all(r["joints"] for r in state["robots"])
        run = (await client.post("/api/demo")).raise_for_status().json()
        assert (await client.post("/api/demo")).status_code == 409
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
    second = (await client.post("/api/demo")).raise_for_status().json()
    await client.post(f"/api/runs/{second['id']}/cancel")
    assert (await until_done(client, second["id"]))["status"] == "cancelled"


async def test_takeover_record_resume_and_failure(console):
    client, _ = console
    arm = f"/api/robots/{ARM}"

    async def command(route, **args):
        return (await client.post(f"{arm}/{route}", json=args)).raise_for_status().json()

    run = (await client.post("/api/demo")).raise_for_status().json()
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

    run = (await client.post("/api/demo")).raise_for_status().json()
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
            assert len(tools) == 7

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
            example = (
                (await asyncio.to_thread(Path("skills/rharness/SKILL.md").read_text))
                .split("```json")[1]
                .split("```")[0]
            )
            plan = json.loads(example)["plan"]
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
