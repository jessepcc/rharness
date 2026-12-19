"""MuJoCo scene measurements, negative paths and real MCP over isolated loopback."""

import asyncio
import math

import pytest
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client

from benchmarks.interactive import passed, trial, workspace
from rharness.client import ToolError, connect
from rharness.contracts import Plan, Task
from rharness.fleet import Fleet
from rharness.interactive import MAX_STEPS, PARK, STEP_M, InteractiveBackend
from rharness.sensors import SensorSource, SensorStore, WifiOccupancy
from rharness.sim import ARM, VACUUM


async def test_visual_replanning_after_exposure():
    row = await trial(0.11, drift=True)
    assert passed(row), row
    assert row["estimate_error_mm"] < 35


async def test_direct_mcp_and_python_use_same_validation_and_motion_state():
    backend = InteractiveBackend(speed=30)
    async with (
        workspace(backend) as (url, _),
        connect(url) as client,
        streamable_http_client(url) as (reader, writer, _),
        ClientSession(reader, writer) as direct,
    ):
        await direct.initialize()
        state = await client.call("get_world_state")
        revision = state["revision"]
        assert (await direct.call_tool("get_world_state", {})).structuredContent == state
        bad_plan = await direct.call_tool("validate_plan", {"plan": {"goal": "bad", "tasks": []}})
        assert bad_plan.isError
        dry = (
            await direct.call_tool(
                "validate_plan",
                {
                    "plan": {
                        "goal": "check",
                        "tasks": [
                            {
                                "id": "m",
                                "robot": ARM,
                                "skill": "move_tool",
                                "params": {"x": 3.2, "y": 1.6},
                            }
                        ],
                    },
                    "expected_revision": revision,
                },
            )
        ).structuredContent
        assert dry["valid"] is True and dry["order"] == ["m"]
        assert (await client.call("get_world_state")) == state
        for robot, skill, params in [
            (VACUUM, "move_tool", {"x": 4, "y": 1.6}),
            (ARM, "suction", {"enabled": 1}),
            (ARM, "move_tool", {"x": 3.1, "y": 1.34}),
            (ARM, "move_tool", {"x": 4, "y": 1.6, "zones": []}),
            (VACUUM, "sweep", {"x": -1, "y": 0}),
            ("unknown", "sweep", {"x": 2, "y": 0}),
        ]:
            args = dict(
                expected_revision=revision, wait=True, robot=robot, skill=skill, params=params
            )
            rejected = await direct.call_tool("dispatch_skill", args)
            with pytest.raises(ToolError) as exc:
                await client.call("dispatch_skill", **args)
            assert rejected.isError and rejected.content == exc.value.result.content
        assert (await client.call("get_world_state")) == state
        args = dict(
            expected_revision=revision,
            wait=True,
            robot=ARM,
            skill="move_tool",
            params={"x": 3.2, "y": 1.6},
        )
        receipt = (await direct.call_tool("dispatch_skill", args)).structuredContent
        assert receipt["status"] == "succeeded"
        assert receipt["world"] == await client.call("get_world_state")
        feedback = receipt["feedback"]
        assert not feedback["reached"] and feedback["steps"] == MAX_STEPS
        assert 0 < math.dist(PARK, feedback["xy"]) <= MAX_STEPS * STEP_M[ARM] + 1e-9
        with pytest.raises(ToolError, match="Stale revision"):
            await client.call("dispatch_skill", **args)
        assert len(backend._fleet.runs) == 1
        # The scheduling lock has gone. The arm is still away from park.
        refused = await client.call(
            "dispatch_skill",
            expected_revision=revision + 1,
            wait=True,
            robot=VACUUM,
            skill="sweep",
            params={"x": 4, "y": 0},
        )
        assert refused["status"] == "failed" and refused["feedback"]["steps"] == 0
        assert not backend._fleet.resources()[0]


async def test_occupancy_loss_interrupts_motion_then_replan_from_actual_pose():
    now = [100.0]
    store = SensorStore(
        [SensorSource(id="wifi", kind="wifi_occupancy", zone="desk", provenance="simulated")],
        clock=lambda: now[0],
        monotonic=lambda: now[0],
    )
    backend = InteractiveBackend(speed=10, sensors=store)
    fleet = Fleet(backend)
    await fleet.start()
    try:

        async def move():
            return await backend.act(backend.revision, ARM, "move_tool", {"x": 3.2, "y": 1.6})

        for occupied in (None, True):
            if occupied is not None:
                store.put_wifi("wifi", now[0], WifiOccupancy(occupied=occupied))
            refused = await move()
            assert refused["status"] == "failed" and refused["feedback"]["steps"] == 0
            assert refused["feedback"]["xy"] == pytest.approx(PARK)
        now[0] += 1
        store.put_wifi("wifi", now[0], WifiOccupancy(occupied=False))
        action = asyncio.create_task(move())
        async with asyncio.timeout(5):
            while backend.readings[ARM]["steps"] < 1:
                await fleet.wait_for_update(fleet.revision)
        now[0] += 3
        paused = await action
        assert paused["status"] == "failed"
        assert 0 < paused["feedback"]["steps"] < MAX_STEPS
        assert paused["world"]["sensors"][0]["status"] == "stale"
        assert not fleet.resources()[0]
        store.put_wifi("wifi", now[0], WifiOccupancy(occupied=False))
        resumed = await move()
        assert resumed["status"] == "succeeded"
        assert math.dist(paused["feedback"]["xy"], resumed["feedback"]["xy"]) <= 0.4 + 1e-9
    finally:
        await fleet.close()


async def test_cancellation_and_concurrent_admission():
    backend = InteractiveBackend(speed=1)
    async with workspace(backend) as (url, _), connect(url) as client, connect(url) as operator:
        revision = (await client.call("get_world_state"))["revision"]
        request = dict(
            expected_revision=revision,
            wait=True,
            robot=VACUUM,
            skill="sweep",
            params={"x": 4, "y": 0},
        )
        task = asyncio.create_task(client.call("dispatch_skill", **request))
        async with asyncio.timeout(5):
            while not backend._fleet.runs:
                await backend._fleet.wait_for_update(backend._fleet.revision)
            last = (await operator.call("get_world_state"))["last_run"]
        assert last["status"] == "running"
        with pytest.raises(ToolError, match="progress"):
            await operator.call("dispatch_skill", **request)
        await operator.call("cancel_skill", run_id=last["id"])
        result = await task
        assert result["status"] == "cancelled"
        assert result["feedback"]["steps"] < MAX_STEPS
        state = await operator.call("get_world_state")
        assert state["last_run"]["status"] == "cancelled"
        assert state["revision"] != revision and not state["quarantine"]


async def test_uncertain_stop_quarantines_and_disallows_further_motion(monkeypatch):
    backend = InteractiveBackend(speed=20)
    fleet = Fleet(backend, grace_s=0.03)
    await fleet.start()
    try:
        started = asyncio.Event()

        async def hang(*args):
            started.set()
            await asyncio.Event().wait()

        monkeypatch.setattr(backend, "execute", hang)
        task = asyncio.create_task(backend.act(backend.revision, ARM, "suction", {"enabled": True}))
        async with asyncio.timeout(3):
            await started.wait()
            fleet.cancel(next(iter(fleet.runs)))
            receipt = await task
        assert receipt["status"] == "failed"
        assert receipt["world"]["revision"] is None
        assert fleet.resources()[1] == {"desk": ARM}
        with pytest.raises(ValueError, match="quarantined"):
            await backend.act(backend.revision, VACUUM, "sweep", {"x": 2, "y": 0})
    finally:
        await fleet.close()


async def test_no_batch_or_bypassed_cap():
    backend = InteractiveBackend(speed=30)
    fleet = Fleet(backend)
    await fleet.start()
    try:
        tasks = [Task(id=i, robot=ARM, skill="suction", params={"enabled": True}) for i in "ab"]
        with pytest.raises(ValueError, match="one action"):
            fleet.dispatch(Plan(goal="two actions", tasks=tasks))
        assert not fleet.runs
        for _ in range(4):
            result = await backend.act(backend.revision, VACUUM, "sweep", {"x": 4.2, "y": 0})
            assert result["status"] == "succeeded"
            assert result["feedback"]["steps"] <= MAX_STEPS
        assert result["feedback"]["xy"][0] > 3
        blocked = await backend.act(backend.revision, ARM, "suction", {"enabled": True})
        assert blocked["status"] == "failed" and blocked["feedback"]["steps"] == 0
        assert "vacuum" in blocked["message"]
    finally:
        await fleet.close()


async def test_interrupted_caller_requests_stop_and_keeps_held_block():
    backend = InteractiveBackend(speed=30)
    fleet = Fleet(backend)
    await fleet.start()
    try:
        for _ in range(4):
            await backend.act(backend.revision, ARM, "move_tool", {"x": 3.127, "y": 1.517})
        grip = await backend.act(backend.revision, ARM, "suction", {"enabled": True})
        assert grip["feedback"]["attached"]
        backend.speed = 1
        task = asyncio.create_task(
            backend.act(backend.revision, ARM, "move_tool", {"x": 4.09, "y": 1.517})
        )
        async with asyncio.timeout(5):
            while backend.readings[ARM]["steps"] < 2:
                await fleet.wait_for_update(fleet.revision)
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
            while fleet.resources()[0]:
                await fleet.wait_for_update(fleet.revision)
        state = backend.observation()
        assert state["last_run"]["status"] == "cancelled"
        assert backend.readings[ARM]["attached"]
        assert not backend.readings[ARM]["parked"]
    finally:
        await fleet.close()
