"""Black-box tests over loopback with the real simulator, WebSocket, MCP client and CLI."""

import asyncio
import io
import json
import signal
import sys

import httpx
import pytest
import websockets
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image

from benchmarks.server import serve_asgi
from rharness.api import create_app
from rharness.fleet import Fleet
from rharness.sensors import SensorSource
from rharness.sim.backend import SimBackend
from rharness.site import Site


@pytest.fixture
async def console():
    fleet = Fleet(SimBackend(seed=5, speed=15), grace_s=4)
    fleet.install(
        Site(
            name="Extra instruments",
            sensors=[
                SensorSource(id="level", label="Tank level", unit="%"),
                SensorSource(id="gate", kind="camera", label="Gate camera"),
            ],
        )
    )
    async with serve_asgi(create_app(fleet), on_shutdown=fleet.begin_shutdown) as url:
        async with httpx.AsyncClient(base_url=url, trust_env=False, timeout=20) as client:
            yield client, url


def inspect(bay="bay_1"):
    task = {"id": "look", "robot": "scout_1", "skill": "inspect_bay", "params": {"bay": bay}}
    return {"goal": "Look at one bay", "tasks": [task]}


async def until_done(client, run_id):
    async with asyncio.timeout(30):
        while True:
            state = (await client.get("/api/state")).json()
            run = next(run for run in state["runs"] if run["id"] == run_id)
            if run["status"] != "running":
                return run
            await asyncio.sleep(0.05)


@pytest.mark.skipif(sys.platform == "win32", reason="POSIX interrupt handling")
async def test_interrupt_ends_the_cli_cleanly_with_a_live_camera(unused_tcp_port):
    url = f"http://127.0.0.1:{unused_tcp_port}"
    process = await asyncio.create_subprocess_exec(
        sys.executable,
        "-m",
        "rharness",
        "--port",
        str(unused_tcp_port),
        "--fleet",
        "scout=1",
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
            assert [robot["id"] for robot in state["robots"]] == ["scout_1"]
            async with (
                client.stream("GET", "/api/sim/view") as stream,
                websockets.connect(url.replace("http:", "ws:") + "/ws") as ws,
            ):
                assert json.loads(await ws.recv())["site"] == state["site"]
                assert b"image/jpeg" in await anext(stream.aiter_bytes())
                process.send_signal(signal.SIGINT)
                _, log = await asyncio.wait_for(process.communicate(), timeout=10)
                assert process.returncode == 0, log.decode()
                assert b"Application shutdown complete" in log and b"ERROR" not in log
    finally:
        if process.returncode is None:
            process.kill()
            await process.wait()


@pytest.mark.parametrize(
    "args",
    [
        ["--backend", "nope"],
        ["--backend", "sim", "--backend", "sim"],
        ["--backend", "ros", "--seed", "1"],
        ["--fleet", "tank=1"],
        ["--site", "missing.json"],
    ],
)
async def test_bad_command_lines_explain_themselves(args):
    process = await asyncio.create_subprocess_exec(
        sys.executable, "-m", "rharness", *args, stderr=asyncio.subprocess.PIPE
    )
    _, log = await asyncio.wait_for(process.communicate(), timeout=20)
    assert process.returncode == 2 and b"rharness: error:" in log and b"Traceback" not in log


async def test_live_state_images_and_cancellation(console):
    client, url = console
    async with websockets.connect(url.replace("http:", "ws:") + "/ws", max_queue=256) as ws:
        assert len(json.loads(await ws.recv())["robots"]) == 4
        run = (await client.post("/api/plans", json=inspect())).raise_for_status().json()
        async with asyncio.timeout(15):
            while json.loads(await ws.recv())["locks"].get("bay_1") != "scout_1":
                pass
        async with client.stream("GET", "/api/cameras/scout_1/mast/stream") as stream:
            assert b"Content-Type: image/jpeg" in await anext(stream.aiter_bytes())
    done = await until_done(client, run["id"])
    assert done["status"] == "succeeded", done
    photo = (await client.get(done["tasks"][0]["image_uri"])).raise_for_status().content
    assert Image.open(io.BytesIO(photo)).size == (480, 360)

    second = (await client.post("/api/plans", json=inspect("bay_3"))).raise_for_status().json()
    await client.post(f"/api/runs/{second['id']}/cancel")
    assert (await until_done(client, second["id"]))["status"] == "cancelled"


async def test_requests_from_other_sites_and_for_missing_things_are_refused(console):
    client, url = console
    attack = await client.post(
        "/api/plans", json=inspect(), headers={"Origin": "https://untrusted.example"}
    )
    assert attack.status_code == 403
    with pytest.raises(websockets.exceptions.InvalidStatus):
        async with websockets.connect(
            url.replace("http:", "ws:") + "/ws", origin="https://untrusted.example"
        ):
            pass
    for path in (
        "/api/cameras/nobody/mast/stream",
        "/api/sensors/nothing/snapshot.jpg",
        "/api/runs/none/tasks/none/image.jpg",
    ):
        assert (await client.get(path)).status_code in (404, 409)
    assert (await client.post("/api/robots/scout_1/quarantine/clear")).status_code == 409


async def test_outside_sensors_report_over_http(console):
    client, _ = console
    put = client.put
    assert (await put("/api/sensors/level/reading", json={"value": 41.5})).status_code == 204
    assert (await put("/api/sensors/unknown/reading", json={"value": 1})).status_code == 404
    # A simulated instrument cannot be spoofed from outside.
    assert (await put("/api/sensors/gas_1/reading", json={"value": 0})).status_code == 409
    assert (await put("/api/sensors/level/reading", json={"value": "NaN"})).status_code in (
        409,
        422,
    )
    picture = io.BytesIO()
    Image.new("RGB", (32, 24), (200, 10, 10)).save(picture, "JPEG")
    assert (await put("/api/sensors/gate/frame", content=picture.getvalue())).status_code == 204
    assert (await put("/api/sensors/gate/frame", content=b"not a jpeg")).status_code == 409
    assert (await put("/api/sensors/gate/frame", content=b"0" * 1_100_000)).status_code == 413
    assert (await client.get("/api/sensors/gate/snapshot.jpg")).content == picture.getvalue()
    sensors = {s["id"]: s for s in (await client.get("/api/state")).json()["sensors"]}
    assert sensors["level"]["value"] == 41.5 and sensors["level"]["status"] == "fresh"


async def test_an_agent_session_over_mcp(console):
    client, url = console
    async with streamable_http_client(url + "/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            hello = await session.initialize()
            assert "describe_site" in hello.instructions
            names = {tool.name for tool in (await session.list_tools()).tools}
            # Clearing a quarantine means a person has looked at the robot.
            assert {"validate_plan", "dispatch_plan", "wait_for_event"} <= names
            assert not any("quarantine" in name for name in names)

            async def call(name, **arguments):
                result = await session.call_tool(name, arguments)
                assert not result.isError, result.content
                return result

            view = await call("get_snapshot", robot="drone_1", camera="gas")
            assert any(block.type == "image" for block in view.content)
            cctv = await call("read_sensor", sensor_id="cctv")
            assert any(block.type == "image" for block in cctv.content)
            flow = (await call("read_sensor", sensor_id="flow_north")).structuredContent
            assert flow["unit"] == "m3/h" and flow["history"]

            bad = inspect("bay_9")
            verdict = (await call("validate_plan", plan=bad)).structuredContent
            assert not verdict["valid"]
            refused = await session.call_tool("dispatch_plan", {"plan": bad})
            assert refused.isError

            sent = (await call("dispatch_plan", plan=inspect("bay_2"))).structuredContent
            async with asyncio.timeout(30):
                cursor = sent["cursor"]
                while True:
                    update = (
                        await call("wait_for_event", after=cursor, timeout_s=10)
                    ).structuredContent
                    cursor = update["cursor"]
                    # Following a run must not resend the site each time.
                    assert not {"goal", "sensors"} & update["world"].keys()
                    if any(
                        e["message"].startswith("Run") or "succeeded" in e["message"]
                        for e in update["events"]
                    ):
                        break
            found = await call("get_task_result", run_id=sent["run_id"], task_id="look")
            assert found.structuredContent["data"]["profile"]
            assert any(block.type == "image" for block in found.content)
    messages = [e["message"] for e in (await client.get("/api/state")).json()["events"]]
    assert any(message.startswith("dispatch_plan") for message in messages)
