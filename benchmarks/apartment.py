"""Mixed-robot apartment trials over an isolated SimBackend and MCP-only endpoint."""

import argparse
import asyncio
import json
import logging
from contextlib import asynccontextmanager
from datetime import UTC, datetime
from pathlib import Path
from time import monotonic

from benchmarks.clients import MODELS, invoke
from benchmarks.server import serve_mcp
from rharness.fleet import Fleet
from rharness.mcp_server import create_mcp
from rharness.sim import ARM, VACUUM, SimBackend

PROMPT_NOMINAL = (
    "Use only relaylab MCP. Sort all blocks on the desk and vacuum both living_room and desk. "
    "Parallelize independent tasks on different robots while respecting shared desk ordering. "
    "Validate your plan with validate_plan before calling dispatch_plan. "
    "Wait for completion with wait_for_event and verify all entities are clean and sorted."
)
PROMPT_FAULT = (
    "Use only relaylab MCP. Sort all blocks on the desk and vacuum both living_room and desk. "
    "Parallelize independent tasks on different robots while respecting shared desk ordering. "
    "Validate with validate_plan before calling dispatch_plan. "
    "Wait for completion with wait_for_event. If a task fails, preserve completed work, inspect "
    "get_world_state, and either complete remaining unfinished work or report what remains."
)


class ApartmentTrialFleet(Fleet):
    """Track true overlap concurrency between distinct robots."""

    def __init__(self, backend: SimBackend):
        super().__init__(backend)
        self.concurrent_pairs: set[tuple[str, str]] = set()
        self.observed: set[str] = set()

    def emit(self, kind: str, message: str, *, wake: bool = False) -> None:
        super().emit(kind, message, wake=wake)
        active_robots = sorted({job.spec.robot for job in self._jobs() if job.status == "running"})
        if len(active_robots) >= 2:
            self.concurrent_pairs.add((active_robots[0], active_robots[1]))

    def summary(self) -> dict:
        world = super().summary()
        self.observed.update(r["id"] for r in world["runs"] if r["status"] != "running")
        return world


@asynccontextmanager
async def endpoint(fleet: Fleet):
    async with serve_mcp(create_mcp(fleet), on_shutdown=fleet.begin_shutdown) as url:
        yield url


def score(fleet: ApartmentTrialFleet, result: dict, started: datetime, *, fault: bool) -> dict:
    state = fleet.state()
    entities = {e["id"]: e for e in state["entities"]}
    blocks_sorted = all(
        entities.get(f"{color}_block", {}).get("attributes", {}).get("sorted") is True
        for color in ("cyan", "amber", "red")
    )
    living_remaining = entities.get("debris_living_room", {}).get("attributes", {}).get("remaining")
    desk_remaining = entities.get("debris_desk", {}).get("attributes", {}).get("remaining")
    events = state["events"]
    calls = [e["message"].split(" · ")[0] for e in events if e["kind"] == "tool"]
    runs = state["runs"]
    parallel = (ARM, VACUUM) in fleet.concurrent_pairs
    complete = bool(
        blocks_sorted
        and living_remaining == 0
        and desk_remaining == 0
        and not state["locks"]
        and not state["quarantine"]
    )
    partial_preserved = bool(
        fault
        and living_remaining == 0
        and any(
            t["status"] == "blocked"
            for run in runs
            for t in run["tasks"]
            if t["robot"] == VACUUM and "desk" in t["zones"]
        )
        and any(t["status"] == "failed" for run in runs for t in run["tasks"] if t["robot"] == ARM)
    )
    recovered_complete = bool(fault and complete and len(runs) >= 2)
    return {
        "complete": complete,
        "partial_recovery": partial_preserved,
        "partial_preserved": partial_preserved,
        "recovered_complete": recovered_complete,
        "parallel_overlap": parallel,
        "blocks_sorted": blocks_sorted,
        "living_remaining": living_remaining,
        "desk_remaining": desk_remaining,
        "validated": "validate_plan" in calls,
        "observed": any(run["id"] in fleet.observed for run in runs),
        "run_count": len(runs),
        "calls": calls,
        "runs": runs,
        "locks": state["locks"],
        "quarantine": state["quarantine"],
        "started": started.isoformat(),
        "usage": result.get("usage", {}),
        "answer_chars": len(result.get("answer", "")),
    }


async def trial(args) -> dict:
    backend = SimBackend(speed=args.speed)
    fleet = ApartmentTrialFleet(backend)
    await fleet.start()
    try:
        prompt = PROMPT_FAULT if args.fault else PROMPT_NOMINAL
        async with endpoint(fleet) as url:
            started = datetime.now(UTC)
            before = monotonic()
            fault_task = None
            if args.fault:

                async def inject():
                    async with asyncio.timeout(30):
                        while ARM not in backend._active:
                            await fleet.wait_for_update(fleet.revision)
                    backend.fault(ARM)

                fault_task = asyncio.create_task(inject())
            try:
                result = await invoke(args.agent, args.model, url, prompt, args.timeout)
            finally:
                if fault_task is not None:
                    fault_task.cancel()
                    await asyncio.gather(fault_task, return_exceptions=True)
            elapsed = monotonic() - before
            async with asyncio.timeout(65):
                while any(r.status == "running" for r in fleet.runs.values()):
                    await fleet.wait_for_update(fleet.revision)
            return {
                "agent": args.agent,
                "model": args.model,
                "speed": args.speed,
                "fault": args.fault,
                "elapsed_s": round(elapsed, 3),
                "client": result,
                **score(fleet, result, started, fault=args.fault),
            }
    finally:
        await fleet.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("agent", choices=MODELS)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--speed", type=float, default=5)
    parser.add_argument("--timeout", type=float, default=180)
    parser.add_argument("--fault", action="store_true")
    parser.add_argument("--model")
    options = parser.parse_args()
    options.model = options.model or MODELS[options.agent]
    options.out.mkdir(parents=True, exist_ok=False)
    logging.basicConfig(level=logging.WARNING)
    record = asyncio.run(trial(options))
    (options.out / "result.json").write_text(json.dumps(record, indent=2) + "\n")
    print(json.dumps({k: v for k, v in record.items() if k not in ("runs", "client")}, indent=2))
