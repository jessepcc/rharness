"""In-process HTTP and MCP checks for the interactive sensor boundary."""

import asyncio
import base64
import io
import sys
from types import SimpleNamespace

import httpx
import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from PIL import Image

from rharness.__main__ import main
from rharness.api import create_app
from rharness.fleet import Fleet
from rharness.interactive import InteractiveBackend, manifests
from rharness.sensors import MAX_JPEG_BYTES, SensorSource, SensorStore
from rharness.sim import ARM, VACUUM

URL = "http://127.0.0.1:8100"
JPEG_HEADERS = {"Content-Type": "image/jpeg"}


@pytest.fixture
def jpeg():
    with io.BytesIO() as output:
        Image.new("RGB", (32, 24), "orange").save(output, format="JPEG")
        return output.getvalue()


@pytest.fixture
async def interactive_client(monkeypatch):
    now = [1_800_000_000.0]
    sensors = SensorStore(
        [
            SensorSource(id="phone", kind="camera", provenance="recorded", max_age_s=1),
            SensorSource(id="wifi", kind="wifi_occupancy", provenance="simulated", zone="desk"),
        ],
        clock=lambda: now[0],
        monotonic=lambda: now[0],
    )
    backend = InteractiveBackend(sensors=sensors)

    async def start(fleet):
        # Keep the production observation, routes and tools while substituting the scene startup.
        backend._fleet = fleet
        backend._scene = SimpleNamespace(score="evaluation-only marker")
        for manifest in manifests().values():
            fleet.register(manifest)
            backend.readings[manifest.id] = {"xy": [0, 0], "steps": 0, "reached": False}

    monkeypatch.setattr(backend, "start", start)
    app = create_app(Fleet(backend))
    started, stop = asyncio.Event(), asyncio.Event()

    async def run_lifespan():
        # AnyIO requires the MCP task group's lifespan to enter and exit in the same task.
        async with app.router.lifespan_context(app):
            started.set()
            await stop.wait()

    task = asyncio.create_task(run_lifespan())
    try:
        await asyncio.wait_for(started.wait(), timeout=5)
        async with httpx.AsyncClient(
            transport=httpx.ASGITransport(app=app), base_url=URL
        ) as client:
            yield client, now
    finally:
        stop.set()
        await task


async def test_sensor_uploads_and_mcp_reads_share_freshness(interactive_client, jpeg):
    client, now = interactive_client
    stamp = {"captured_at": now[0]}
    async with streamable_http_client(f"{URL}/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            tools = await session.list_tools()
            assert {t.name for t in tools.tools} == {
                "list_robots",
                "get_world_state",
                "validate_plan",
                "dispatch_plan",
                "dispatch_skill",
                "cancel_skill",
                "wait_for_event",
                "get_snapshot",
                "read_sensor",
            }

            initial = (await session.call_tool("get_world_state", {})).structuredContent
            assert {source["status"] for source in initial["sensors"]} == {"missing"}
            assert {robot["id"] for robot in initial["robots"]} == {ARM, VACUUM}
            assert set(initial) == {
                "revision",
                "cursor",
                "robots",
                "entities",
                "sensors",
                "desk",
                "max_steps",
                "last_run",
                "locks",
                "blocked_zones",
                "quarantine",
            }
            assert "evaluation-only marker" not in str(initial)

            phone = await client.put(
                "/sensors/phone/jpeg", params=stamp, headers=JPEG_HEADERS, content=jpeg
            )
            wifi = await client.put(
                "/sensors/wifi/occupancy", params=stamp, json={"occupied": False, "confidence": 0.8}
            )
            assert phone.status_code == wifi.status_code == 200
            assert phone.json()["id"] == "phone"
            assert wifi.json()["id"] == "wifi"
            assert phone.json()["provenance"] == "recorded"
            assert wifi.json()["provenance"] == "simulated"
            assert "jpeg" not in phone.json()

            observed = (await session.call_tool("get_world_state", {})).structuredContent
            assert observed["revision"] == initial["revision"]
            assert observed["sensors"] == [phone.json(), wifi.json()]
            frame = await session.call_tool("read_sensor", {"source_id": "phone"})
            wifi_read = await session.call_tool("read_sensor", {"source_id": "wifi"})
            assert frame.structuredContent == phone.json()
            assert [content.type for content in frame.content] == ["text", "image"]
            assert frame.content[1].mimeType == "image/jpeg"
            assert base64.b64decode(frame.content[1].data) == jpeg
            assert wifi_read.structuredContent == wifi.json()
            assert [content.type for content in wifi_read.content] == ["text"]

            assert (await session.call_tool("read_sensor", {"source_id": ARM})).isError
            assert (await session.call_tool("get_snapshot", {"robot": "phone"})).isError

            now[0] += 2
            frame = await session.call_tool("read_sensor", {"source_id": "phone"})
            wifi_read = await session.call_tool("read_sensor", {"source_id": "wifi"})
            for stale in (frame, wifi_read):
                assert stale.structuredContent["status"] == "stale"
                assert stale.structuredContent["captured_at"] == stamp["captured_at"]
                assert [content.type for content in stale.content] == ["text"]
            assert frame.structuredContent["width"] is None
            assert wifi_read.structuredContent["occupancy"] is None


async def test_ingress_rejects_bad_samples_and_preserves_the_latest(interactive_client, jpeg):
    client, now = interactive_client
    stamp = {"captured_at": now[0]}
    phone = "/sensors/phone/jpeg"
    wifi = "/sensors/wifi/occupancy"
    accepted = await client.put(phone, params=stamp, headers=JPEG_HEADERS, content=jpeg)
    assert accepted.status_code == 200

    async def oversized_upload():
        yield b"x" * MAX_JPEG_BYTES
        yield b"y"

    requests = [
        (phone, {"content": jpeg}, 415),
        (phone, {"headers": JPEG_HEADERS, "content": b"broken\xff\xd9"}, 409),
        (phone, {"headers": JPEG_HEADERS, "content": oversized_upload()}, 413),
        ("/sensors/unconfigured/jpeg", {"headers": JPEG_HEADERS, "content": jpeg}, 409),
        ("/sensors/wifi/jpeg", {"headers": JPEG_HEADERS, "content": jpeg}, 409),
        (wifi, {"json": {"occupied": "false"}}, 422),
        (wifi, {"json": {"occupied": True, "ground_truth": False}}, 422),
        (wifi, {"headers": {"Content-Type": "application/json"}, "content": b" " * 1025}, 413),
    ]
    for path, payload, status in requests:
        response = await client.put(path, params=stamp, **payload)
        assert response.status_code == status, (path, response.text)
        assert "broken" not in response.text

    for invalid_time in (now[0], now[0] - 1, now[0] + 1, "NaN"):
        response = await client.put(
            phone, params={"captured_at": invalid_time}, headers=JPEG_HEADERS, content=jpeg
        )
        assert response.status_code == 409
    assert (await client.put(phone, headers=JPEG_HEADERS, content=jpeg)).status_code == 422

    async with streamable_http_client(f"{URL}/mcp", http_client=client) as (reader, writer, _):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            observed = (await session.call_tool("get_world_state", {})).structuredContent
            assert observed["sensors"][0] == accepted.json()
            assert observed["sensors"][1]["status"] == "missing"


async def test_interactive_profile_is_local_and_exposes_no_alternate_controls(interactive_client):
    client, now = interactive_client
    path = "/sensors/wifi/occupancy"
    payload = {"params": {"captured_at": now[0]}, "json": {"occupied": False}}
    for origin in ("https://external.example", URL.replace("http:", "https:")):
        assert (await client.put(path, headers={"origin": origin}, **payload)).status_code == 403
    assert (
        await client.put(path, headers={"host": "external.example"}, **payload)
    ).status_code == 400
    assert (await client.put(path, headers={"origin": URL}, **payload)).status_code == 200
    for method, route in (
        ("GET", "/api/state"),
        ("POST", "/api/demo"),
        ("POST", "/api/plans"),
        ("POST", "/api/relay/shuffle"),
        ("POST", "/api/robots/arm_01/leader"),
    ):
        assert (await client.request(method, route)).status_code == 404


@pytest.mark.parametrize("config", ["[", '{"kind":"camera"}', '[{"id":"phone","kind":"camera"}]'])
def test_cli_rejects_malformed_sensor_configuration(config, tmp_path, monkeypatch, capsys):
    path = tmp_path / "sensors.json"
    path.write_text(config)
    monkeypatch.setattr(
        sys, "argv", ["rharness", "--backend", "interactive", "--sensors", str(path)]
    )
    with pytest.raises(SystemExit) as error:
        main()
    assert error.value.code == 2
    assert "error:" in capsys.readouterr().err
