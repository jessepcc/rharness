"""Matched, live agent trials. Each session gets a new simulator and a loopback MCP port."""

import argparse
import asyncio
import json
import logging
import socket
from contextlib import asynccontextmanager
from datetime import UTC, datetime
from itertools import product
from pathlib import Path
from random import Random
from time import monotonic

import uvicorn

from benchmarks.clients import MODELS, invoke
from rharness.fleet import Fleet
from rharness.mcp_server import create_mcp
from rharness.relay import RelayBackend

MODES = {"goal": "deliver_parcel", "plan": "dispatch_plan"}
LEVELS = ("brief", "guided", "detailed")


def instruction(mode: str, level: str) -> str:
    parts = [
        f"Use only relaylab MCP to deliver the simulated parcel to the opposite dock via {MODES[mode]}.",
        "Verify completion. Report the run ID, handoff and final station.",
        "No shell, files, browser, images or other services. If relaylab is unavailable, stop.",
    ]
    if level == "cost":
        parts.append("Minimize total straight-line carry distance.")
    if level in ("guided", "detailed"):
        parts += [
            "Inspect the live robots and world first. Respect blocked pads.",
            "Choose only the destination and let the fleet plan."
            if mode == "goal"
            else "Choose the carriers and an open shared station yourself. Submit one dependent plan.",
            "Minimize total straight-line carry distance. Wait for the whole mission.",
        ]
    if level == "detailed":
        parts += [
            "Use list_robots and get_world_state. Match station IDs to the advertised skill schemas.",
            "Pass only the destination station ID."
            if mode == "goal"
            else "Compare feasible paths using station xyz. Each task needs id, robot, skill and params. "
            "Use source and target IDs. Each next task must depend on the preceding task ID via depends_on.",
            "Keep the run ID and cursor. Use wait_for_event(after=cursor), advancing after each wake "
            "until that run ends. Do not dispatch twice. Check succeeded, parcel.at at the destination, "
            "held_by null and no remaining locks. Report failure honestly.",
        ]
    return " ".join(parts)


class TrialFleet(Fleet):
    """Observe actual parcel transitions and whether MCP returned a terminal world."""

    def __init__(self, backend):
        super().__init__(backend)
        self.positions = []
        self.observed = set()

    def observe(self, robot, **kwargs):
        super().observe(robot, **kwargs)
        parcel = self.backend.parcel
        pair = [parcel["at"], parcel["held_by"]]
        if not self.positions or self.positions[-1] != pair:
            self.positions.append(pair)

    def summary(self):
        world = super().summary()
        self.observed.update(r["id"] for r in world["runs"] if r["status"] != "running")
        return world


@asynccontextmanager
async def endpoint(fleet: Fleet, mode: str):
    # MCP only. The dashboard and REST route preview must not be available to the planner.
    app = create_mcp(fleet, control=mode).streamable_http_app()
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        server = uvicorn.Server(uvicorn.Config(app, log_level="error", timeout_graceful_shutdown=2))
        task = asyncio.create_task(server.serve(sockets=[sock]))
        try:
            async with asyncio.timeout(10):
                while not server.started:
                    if task.done():
                        await task
                        raise RuntimeError("MCP endpoint failed to start")
                    await asyncio.sleep(0.01)
            yield f"http://127.0.0.1:{sock.getsockname()[1]}/mcp"
        finally:
            fleet.begin_shutdown()
            server.should_exit = True
            await task


def score(fleet: TrialFleet, initial: dict, result: dict, started: datetime) -> dict:
    state = fleet.state()
    relay, runs = state["relay"], state["runs"]
    run = runs[0] if len(runs) == 1 else None
    target = initial["destination"]
    delivered = bool(
        run
        and run["status"] == "succeeded"
        and relay["verified"]
        and relay["parcel"]["at"] == target
        and relay["parcel"]["held_by"] is None
        and not state["locks"]
        and not state["quarantine"]
    )
    events = state["events"]
    calls = [e["message"].split(" · ")[0] for e in events if e["kind"] == "tool"]
    accepted = [datetime.fromisoformat(e["at"]) for e in events if e["kind"] == "mission"]
    terminals = [
        datetime.fromisoformat(e["at"]) for e in events if e["kind"] == "task" and e["wake"]
    ]
    return {
        "delivered": delivered,
        "observed": bool(run and run["id"] in fleet.observed),
        "reported_id": bool(run and run["id"] in result.get("answer", "")),
        "dispatch_s": (accepted[0] - started).total_seconds() if accepted else None,
        "motion_s": (terminals[-1] - accepted[0]).total_seconds()
        if accepted and terminals
        else None,
        "calls": calls,
        "runs": runs,
        "events": events,
        "positions": fleet.positions,
        "parcel": relay["parcel"],
        "locks": state["locks"],
        "quarantine": state["quarantine"],
    }


async def trial(args, seed, block, mode, level, dest):
    backend = RelayBackend(speed=args.speed, seed=seed)
    fleet = TrialFleet(backend)
    await fleet.start()
    try:
        if block:
            await backend.pad(backend.telemetry()["relay"]["route"][0]["target"], True)
        initial = backend.telemetry()["relay"]
        prompt = instruction(mode, level)
        async with endpoint(fleet, mode) as url:
            started = datetime.now(UTC)
            before = monotonic()
            result = await invoke(args.agent, args.model, url, prompt, args.timeout)
            elapsed = monotonic() - before
            # Distinguish early agent exits from a physical failure, without sending more commands.
            async with asyncio.timeout(65):
                while any(r.status == "running" for r in fleet.runs.values()):
                    await fleet.wait_for_update(fleet.revision)
            record = {
                "agent": args.agent,
                "model": args.model,
                "speed": args.speed,
                "seed": seed,
                "block_preferred": block,
                "mode": mode,
                "level": level,
                "prompt": prompt,
                "started": started.isoformat(),
                "elapsed_s": elapsed,
                "initial": initial,
                "tools": fleet.tools,
                "client": result,
                **score(fleet, initial, result, started),
            }
            for run in fleet.runs.values():
                for i, job in enumerate(run.jobs.values(), 1):
                    if job.image:
                        (dest / f"{run.id}-{i}.jpg").write_bytes(job.image)
            return record
    finally:
        await fleet.close()


def schedule(seed: int, layouts: int, *, levels=LEVELS):
    seeds = Random(seed).sample(range(2**31), layouts)
    cases = list(product(enumerate(seeds), MODES, levels))
    Random(seed + 1).shuffle(cases)
    return [(s, i % 4 >= 2, m, level) for (i, s), m, level in cases]


async def run(args):
    levels = (args.level,) if args.level else LEVELS
    for seed, block, mode, level in schedule(args.seed, args.layouts, levels=levels):
        if args.mode and mode != args.mode:
            continue
        dest = args.out / args.agent / f"{seed}-{mode}-{level}"
        dest.mkdir(parents=True, exist_ok=False)
        print(f"{dest.name} starting", flush=True)
        record = await trial(args, seed, block, mode, level, dest)
        (dest / "result.json").write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n")
        print(
            dest.name,
            "delivered",
            record["delivered"],
            "in",
            round(record["elapsed_s"], 2),
            "s",
            record["calls"],
            flush=True,
        )
        if record["client"].get("exit") != 0:
            raise SystemExit("CLI error. See the last record before starting another batch.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("agent", choices=MODELS)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seed", type=int, default=20261215)
    parser.add_argument("--layouts", type=int, default=1)
    parser.add_argument("--speed", type=float, default=3)
    parser.add_argument("--timeout", type=float, default=150)
    parser.add_argument("--mode", choices=MODES)
    parser.add_argument("--level", choices=(*LEVELS, "cost"))
    parser.add_argument("--model")
    options = parser.parse_args()
    if options.layouts < 1 or options.timeout <= 0:
        parser.error("layouts and timeout must be positive")
    options.model = options.model or MODELS[options.agent]
    logging.basicConfig(level=logging.WARNING)
    asyncio.run(run(options))
