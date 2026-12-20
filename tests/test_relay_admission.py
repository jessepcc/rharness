"""Exercise consumer-authored missions against the simulated relay backend."""

import asyncio

import pytest
from mcp.server.fastmcp.exceptions import ToolError
from relay_route import route

from rharness.contracts import Plan
from rharness.fleet import Fleet
from rharness.mcp_server import create_mcp
from rharness.relay import RelayBackend


@pytest.fixture
async def relay_fleet():
    fleet = Fleet(RelayBackend(seed=7, speed=50))
    await fleet.start()
    try:
        yield fleet
    finally:
        await fleet.close()


def build_plan(fleet):
    world = fleet.state()["relay"]
    tasks = []
    for i, leg in enumerate(
        route(fleet.backend._scene, world["parcel"]["at"], world["destination"])
    ):
        tasks.append(
            {
                "id": f"leg_{i}",
                "robot": leg.robot,
                "skill": leg.skill,
                "params": {"source": leg.source, "target": leg.target},
                "depends_on": [tasks[-1]["id"]] if tasks else [],
            }
        )
    return {"goal": "Deliver the parcel", "tasks": tasks}


async def test_invalid_trajectory_is_rejected_before_moving(relay_fleet):
    fleet = relay_fleet
    world = fleet.state()["relay"]
    plan = build_plan(fleet)
    first, second = plan["tasks"]
    first_pad = first["params"]["target"]
    other_pad = next(
        s["id"] for s in world["stations"] if s["id"] != first_pad and len(s["reachable_by"]) > 1
    )

    second["depends_on"] = []
    with pytest.raises(ValueError, match="must depend on the preceding transfer"):
        fleet.dispatch(Plan.model_validate(plan))

    second["depends_on"] = [first["id"]]
    second["params"]["source"] = other_pad
    with pytest.raises(ValueError, match=f"must pick up the parcel at {first_pad}"):
        fleet.dispatch(Plan.model_validate(plan))

    second["params"] = {"source": first_pad, "target": other_pad}
    await fleet.backend.pad(other_pad, True)
    with pytest.raises(ValueError, match="leg_1 uses a blocked station"):
        fleet.dispatch(Plan.model_validate(plan))

    assert not fleet.runs and not fleet.resources()[0]
    assert fleet.state()["relay"]["parcel"] == world["parcel"]


async def test_raw_plan_owns_the_parcel_until_arms_finish(relay_fleet, monkeypatch):
    fleet = relay_fleet
    backend = fleet.backend
    world = fleet.state()["relay"]
    plan = build_plan(fleet)
    first, final = plan["tasks"]
    plan["tasks"].reverse()
    observed = asyncio.Event()
    finish = asyncio.Event()
    observe = backend._observe

    async def pause_after_placement(robot):
        observation = await observe(robot)
        if (
            not observed.is_set()
            and asyncio.current_task() == run.jobs[final["id"]].worker
            and backend.parcel["at"] == world["destination"]
        ):
            observed.set()
            await finish.wait()
        return observation

    monkeypatch.setattr(backend, "_observe", pause_after_placement)
    run = fleet.dispatch(Plan.model_validate(plan))
    assert list(run.jobs) == [first["id"], final["id"]]
    assert fleet.state()["relay"]["run_id"] == run.id
    try:
        with pytest.raises(ValueError, match="Finish the current mission first"):
            fleet.dispatch(Plan.model_validate(plan))
        await asyncio.wait_for(observed.wait(), timeout=10)
        current = fleet.state()["relay"]
        assert current["parcel"]["at"] == world["destination"]
        assert not current["verified"] and run.status == "running"
    finally:
        finish.set()

    await asyncio.wait_for(run.jobs[final["id"]].worker, timeout=10)
    current = fleet.state()["relay"]
    assert run.status == "succeeded" and current["verified"]
    assert current["run_id"] == run.id

    await backend.shuffle(world["seed"])
    assert fleet.state()["relay"] == world


async def test_world_revision_guards_relay_dispatch_over_mcp(relay_fleet):
    fleet = relay_fleet
    server = create_mcp(fleet)

    async def call(name, **arguments):
        _, result = await server.call_tool(name, arguments)
        return result

    revision = (await call("get_world_state"))["revision"]
    # The idle sensor loop re-observes every arm twice a second. That is not a change.
    await asyncio.sleep(1.2)
    await call("list_robots")
    assert (await call("get_world_state"))["revision"] == revision

    plan = build_plan(fleet)
    checked = await call("validate_plan", plan=plan, expected_revision=revision)
    assert checked["valid"], checked["error"]

    world = fleet.state()["relay"]
    used = {task["params"]["target"] for task in plan["tasks"]}
    spare = next(
        s["id"] for s in world["stations"] if len(s["reachable_by"]) > 1 and s["id"] not in used
    )
    await fleet.backend.pad(spare, True)
    stale = await call("validate_plan", plan=plan, expected_revision=revision)
    assert not stale["valid"] and "Stale revision" in stale["error"]
    with pytest.raises(ToolError, match="Stale revision"):
        await call("dispatch_plan", plan=plan, expected_revision=revision)

    fresh = (await call("get_world_state"))["revision"]
    accepted = await call("dispatch_plan", plan=plan, expected_revision=fresh)
    run = fleet.runs[accepted["run_id"]]

    async def finished():
        while run.status == "running":
            await fleet.wait_for_update(fleet.revision)

    await asyncio.wait_for(finished(), timeout=20)
    assert run.status == "succeeded" and fleet.state()["relay"]["verified"]
