"""Isolated, model-free desk trials. Only this evaluator has access to the simulator."""

import argparse
import asyncio
import base64
import json
import logging
import platform
import socket
import time
from contextlib import asynccontextmanager
from importlib.metadata import version
from math import dist
from pathlib import Path

import httpx
import uvicorn
from mcp.types import ImageContent

from benchmarks.desk_policy import tidy
from rharness.api import create_app
from rharness.client import connect
from rharness.fleet import Fleet
from rharness.interactive import MAX_STEPS, InteractiveBackend
from rharness.sensors import SensorSource, SensorStore
from rharness.sim import ARM, VACUUM


@asynccontextmanager
async def workspace(backend: InteractiveBackend):
    """Create one scene, one loopback listener and a separate HTTP producer client."""
    fleet = Fleet(backend)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        url = f"http://127.0.0.1:{sock.getsockname()[1]}"
        server = uvicorn.Server(uvicorn.Config(create_app(fleet), log_level="error"))
        task = asyncio.create_task(server.serve(sockets=[sock]))
        try:
            async with asyncio.timeout(30):
                while not server.started:
                    if task.done():
                        await task
                        raise RuntimeError("Simulator did not start")
                    await asyncio.sleep(0.02)
            async with httpx.AsyncClient(base_url=url, trust_env=False) as producer:
                yield url + "/mcp", producer
        finally:
            fleet.begin_shutdown()
            server.should_exit = True
            await asyncio.wait_for(task, timeout=10)


def sources() -> SensorStore:
    return SensorStore(
        [
            SensorSource(id="phone", kind="camera", provenance="simulated", max_age_s=10),
            SensorSource(
                id="wifi", kind="wifi_occupancy", provenance="simulated", zone="desk", max_age_s=60
            ),
        ]
    )


def place(scene, offset: float) -> list[float]:
    import mujoco

    scene.data.mocap_pos[scene._block_ids["cyan"], 0] += offset
    mujoco.mj_forward(scene.model, scene.data)
    return scene._block_position("cyan")[:2].tolist()


def evaluate(scene) -> dict:
    return {
        "cyan_in_bin": scene._sorted("cyan"),
        "desk_dirt_remaining": sum(
            1 for name, _ in scene._dirt["desk"] if scene.data.body(name).xpos[2] > 0
        ),
        "parked_empty": scene._parked(),
        "vacuum_exited": dist(scene.observe(VACUUM)[0][:2], (2.9, -1.1)) < 1e-5,
    }


def save_history(path: Path, history: list) -> None:
    """Preserve the full protocol exchange and the exact agent-visible JPEGs."""
    with path.open("x") as stream:
        for index, (name, args, receipt) in enumerate(history):
            record = {"tool": name, "args": args, "receipt": receipt.model_dump(mode="json")}
            print(json.dumps(record, separators=(",", ":")), file=stream)
            for item in receipt.content:
                if isinstance(item, ImageContent):
                    image = path.with_suffix(f".view-{index}.jpg")
                    image.write_bytes(base64.b64decode(item.data, validate=True))


async def trial(offset: float, *, drift: bool = False, evidence: Path | None = None) -> dict:
    """In the drift case the block moves after exposure but before the first action."""
    backend = InteractiveBackend(speed=40, sensors=sources())
    async with workspace(backend) as (url, producer):
        scene = backend._scene
        xy = await backend._call(place, scene, 0 if drift else offset)
        # The simulated phone shares the calibrated bench view. Exercise real ingress.
        frame = await backend.capture(ARM)
        response = await producer.put(
            "/sensors/phone/jpeg",
            params={"captured_at": time.time()},
            headers={"Content-Type": "image/jpeg"},
            content=frame,
        )
        response.raise_for_status()
        if drift:
            xy = await backend._call(place, scene, offset)
        response = await producer.put(
            "/sensors/wifi/occupancy", params={"captured_at": time.time()}, json={"occupied": False}
        )
        response.raise_for_status()

        async with connect(url) as client:
            try:
                result = await tidy(client, camera="phone")
            finally:
                if evidence:
                    await asyncio.to_thread(save_history, evidence, client.history)
        if evidence:
            final = await backend.capture(VACUUM)
            await asyncio.to_thread(evidence.with_suffix(".final.jpg").write_bytes, final)
        actions = [r.structuredContent for name, _, r in client.history if name == "act"]
        truth = await backend._call(evaluate, scene)
        return {
            "offset_m": offset,
            "moved_after_exposure": drift,
            "estimate_error_mm": round(dist(result["pick_xy"], xy) * 1000, 2),
            "actions": len(actions),
            "arm_actions": sum(a["observation"]["last_run"]["robot"] == ARM for a in actions),
            "vacuum_actions": sum(a["observation"]["last_run"]["robot"] == VACUUM for a in actions),
            "partial_moves": sum(
                a["status"] == "succeeded" and not a["feedback"]["reached"] for a in actions
            ),
            "failed_actions": sum(a["status"] != "succeeded" for a in actions),
            "max_steps": max(a["feedback"]["steps"] for a in actions),
            "images": sum(name in ("get_snapshot", "read_sensor") for name, _, _ in client.history),
            "resources_free": not backend._fleet.resources()[0],
            **truth,
        }


def passed(row: dict) -> bool:
    return (
        row["cyan_in_bin"]
        and row["parked_empty"]
        and row["vacuum_exited"]
        and row["resources_free"]
        and row["desk_dirt_remaining"] == 0
        and row["max_steps"] <= MAX_STEPS
        and row["arm_actions"] > 0
        and row["vacuum_actions"] > 0
        and row["partial_moves"] > 0
        and row["failed_actions"] == int(row["moved_after_exposure"])
        and row["images"] == 1 + int(row["moved_after_exposure"])
    )


async def main(out: Path) -> None:
    logging.getLogger("httpx").setLevel(logging.WARNING)
    logging.getLogger("mcp").setLevel(logging.WARNING)
    report = {
        "platform": platform.platform(),
        "python": platform.python_version(),
        "packages": {k: version(k) for k in ("mujoco", "pillow", "numpy", "mcp")},
        "trials": [],
    }
    for i, (offset, drift) in enumerate(
        [(-0.02, False), (0.0, False), (0.07, False), (0.11, True)]
    ):
        row = await trial(offset, drift=drift, evidence=out / f"trial-{i}.jsonl")
        report["trials"].append(row)
        print(json.dumps(row), flush=True)
        (out / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    if not all(map(passed, report["trials"])):
        raise SystemExit("One or more desk checks failed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="new directory for this run")
    output = parser.parse_args().out
    output.mkdir(parents=True, exist_ok=False)
    asyncio.run(main(output))
