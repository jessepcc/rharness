"""Loopback MCP tests for the mixed-robot apartment benchmark (no model keys required)."""

import asyncio
from datetime import UTC, datetime

from apartment_plan import DEMO
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

from benchmarks.apartment import ApartmentTrialFleet, endpoint, score
from rharness.sim import ARM, SimBackend


async def _run_plan_over_mcp(fleet: ApartmentTrialFleet, *, inject_fault: bool):
    async with endpoint(fleet) as url:
        started = datetime.now(UTC)
        async with (
            streamable_http_client(url) as (read, write, _),
            ClientSession(read, write) as session,
        ):
            await session.initialize()
            plan = DEMO.model_dump(mode="json")
            dry = (await session.call_tool("validate_plan", {"plan": plan})).structuredContent
            assert dry["valid"] is True and dry["error"] is None
            dispatched = (
                await session.call_tool("dispatch_plan", {"plan": plan})
            ).structuredContent
            if inject_fault:
                async with asyncio.timeout(5):
                    while ARM not in fleet.backend._active:
                        await fleet.wait_for_update(fleet.revision)
                fleet.backend.fault(ARM)
            cursor = dispatched["cursor"]
            async with asyncio.timeout(30):
                while True:
                    event = (
                        await session.call_tool(
                            "wait_for_event", {"after": cursor, "timeout_s": 10}
                        )
                    ).structuredContent
                    cursor = event["cursor"]
                    run = next(r for r in event["world"]["runs"] if r["id"] == dispatched["run_id"])
                    if run["status"] != "running":
                        break
            return score(fleet, {"answer": "done"}, started, fault=inject_fault)


async def test_apartment_nominal_parallel_completion():
    fleet = ApartmentTrialFleet(SimBackend(speed=10))
    await fleet.start()
    try:
        record = await _run_plan_over_mcp(fleet, inject_fault=False)
        assert record["complete"] is True, record
        assert record["parallel_overlap"] is True, record
        assert record["validated"] is True
        assert record["observed"] is True
        assert record["blocks_sorted"] is True
        assert record["living_remaining"] == 0 and record["desk_remaining"] == 0
    finally:
        await fleet.close()


async def test_apartment_fault_preserves_independent_branch():
    fleet = ApartmentTrialFleet(SimBackend(speed=10))
    await fleet.start()
    try:
        record = await _run_plan_over_mcp(fleet, inject_fault=True)
        assert record["complete"] is False
        assert record["partial_recovery"] is True, record
        assert record["parallel_overlap"] is True, record
        assert record["living_remaining"] == 0
        assert record["validated"] is True
        assert record["observed"] is True
    finally:
        await fleet.close()


def test_published_apartment_trials_csv():
    import csv
    from pathlib import Path

    path = Path(__file__).parents[1] / "docs/apartment-trials.csv"
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == 4
    expected_keys = {
        "agent",
        "model",
        "condition",
        "complete",
        "parallel_overlap",
        "partial_preserved",
        "validated",
        "observed",
        "blocks_sorted",
        "living_remaining",
        "desk_remaining",
        "runs",
        "calls",
        "elapsed_s",
        "cli_exit",
    }
    assert all(set(r) == expected_keys for r in rows)
    codex_rows = [r for r in rows if r["agent"] == "codex"]
    assert len(codex_rows) == 2
    assert all(
        r["complete"] == r["parallel_overlap"] == r["validated"] == "True" for r in codex_rows
    )
    assert any(r["condition"] == "fault" and r["partial_preserved"] == "True" for r in codex_rows)
