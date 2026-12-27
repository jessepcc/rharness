import asyncio

import httpx
import pytest
from fakes import ARM, DEMO, MANIFESTS, ROVER, single
from mcp.server.fastmcp.exceptions import ToolError
from pydantic import ValidationError

from rharness import fleet as scheduler
from rharness.api import create_app
from rharness.contracts import Entity, Plan, Skill, StopUnconfirmed, Task, TaskRef
from rharness.mcp_server import create_mcp


@pytest.mark.parametrize(
    "deps",
    [
        [("x", ["x"])],
        [("a", ["b"]), ("b", ["a"])],
        [("a", ["absent"])],
        [("a", []), ("a", [])],
        [("a", []), ("b", ["a", "a"])],
    ],
)
def test_reject_invalid_graph(deps):
    with pytest.raises(ValidationError):
        Plan(
            goal="invalid",
            tasks=[
                Task(id=id, robot=ARM, skill="work", depends_on=parents) for id, parents in deps
            ],
        )


@pytest.mark.parametrize(
    "patch",
    [
        {"robot": "absent"},
        {"skill": "fly"},
        {"params": {"zone": "garage"}},
        {"params": {"zone": "north", "zones": []}},
        {"params": {}},
    ],
)
async def test_invalid_last_action_is_atomic(fleet, patch):
    data = DEMO.model_dump()
    data["tasks"][-1].update(patch)
    with pytest.raises(ValueError):
        fleet.dispatch(Plan.model_validate(data))
    assert not fleet.runs and not fleet.resources()[0] and fleet.backend.calls.empty()


def test_agent_cannot_inject_locks_or_unbounded_timeouts():
    for fields in [
        {"zones": []},
        {"timeout_s": 0},
        {"timeout_s": float("nan")},
        {"timeout_s": float("inf")},
    ]:
        with pytest.raises(ValidationError):
            Task(id="a", robot=ARM, skill="work", **fields)
    with pytest.raises(ValidationError):
        Skill(
            name="x",
            description="x",
            params_schema={"$ref": "https://example.com/schema"},
        )


async def test_demo_parallelism_handoff_and_snapshots(fleet):
    b = fleet.backend
    run = fleet.dispatch(DEMO)
    assert {await b.started(), await b.started()} == {(ARM, None), (ROVER, "south")}
    assert fleet.resources()[1] == {"north": ARM, "south": ROVER}
    fleet.frame(ARM, "cam", b"before")
    await b.complete(ROVER)
    assert b.calls.empty()
    await b.complete(ARM)
    assert await b.started() == (ROVER, "north")
    fleet.frame(ARM, "cam", b"after")
    assert run.jobs["north_work"].image == b"before"
    assert fleet.resources()[1] == {"north": ROVER}
    await b.complete(ROVER)
    assert run.status == "succeeded" and fleet.resources() == (set(), {})


async def test_failure_blocks_only_descendants(fleet):
    run = fleet.dispatch(DEMO)
    await fleet.backend.started()
    await fleet.backend.started()
    await fleet.backend.complete(ARM, False)
    assert run.jobs["north_patrol"].status == "blocked"
    assert run.jobs["south_patrol"].status == "running"
    await fleet.backend.complete(ROVER)
    assert run.status == "failed" and fleet.backend.calls.empty()


async def test_run_blocked_by_a_failed_cross_run_prerequisite_reports_failed(fleet):
    first = fleet.dispatch(single(ARM))
    await fleet.backend.started()
    later = Task(
        id="later",
        robot=ROVER,
        skill="patrol",
        params={"zone": "south"},
        after_tasks=[TaskRef(run_id=first.id, task_id="test")],
    )
    second = fleet.dispatch(Plan(goal="after", tasks=[later]))
    await fleet.backend.complete(ARM, False)
    assert first.status == "failed"
    assert second.jobs["later"].status == "blocked"
    # Nothing in the second run executed, so it must not read as succeeded.
    assert second.status == "failed" and fleet.backend.calls.empty()


async def test_cancelled_prerequisite_keeps_the_run_cancelled(fleet):
    chain = Plan(
        goal="chain",
        tasks=[
            Task(id="sort", robot=ARM, skill="work"),
            Task(
                id="clean",
                robot=ROVER,
                skill="patrol",
                params={"zone": "north"},
                depends_on=["sort"],
            ),
        ],
    )
    run = fleet.dispatch(chain)
    await fleet.backend.started()
    fleet.cancel(run.id, "sort")
    await fleet.backend.complete(ARM)
    assert run.jobs["sort"].status == "cancelled"
    assert run.jobs["clean"].status == "blocked"
    assert run.status == "cancelled"


async def test_agent_revision_ignores_reads_and_motion_but_not_world_changes(fleet):
    server = create_mcp(fleet)

    async def call(name, **arguments):
        _, result = await server.call_tool(name, arguments)
        return result

    revision = (await call("get_world_state"))["revision"]
    await call("list_robots")
    fleet.observe(ARM, pose=[0.1, 0.2, 0.3], joints={"shoulder": 0.4})
    plan = single(ARM).model_dump()
    checked = await call("validate_plan", plan=plan, expected_revision=revision)
    assert checked["valid"], checked["error"]
    accepted = await call("dispatch_plan", plan=plan, expected_revision=revision)
    await fleet.backend.started()

    running = (await call("get_world_state"))["revision"]
    assert running > revision
    fleet.backend.pending[ARM][1](0.5, "Halfway")
    assert (await call("get_world_state"))["revision"] == running

    other = single(ROVER, zone="south").model_dump()
    stale = await call("validate_plan", plan=other, expected_revision=revision)
    assert not stale["valid"] and "Stale revision" in stale["error"]
    with pytest.raises(ToolError, match="Stale revision"):
        await call("dispatch_plan", plan=other, expected_revision=revision)
    fleet.observe(ROVER, occupied_zones=["south"])
    assert (await call("get_world_state"))["revision"] > running

    await fleet.backend.complete(ARM)
    assert fleet.runs[accepted["run_id"]].status == "succeeded"


async def test_cross_run_zone_gate_and_cancel_handshake(fleet):
    b = fleet.backend
    first = fleet.dispatch(single())
    await b.started()
    second = fleet.dispatch(single(ROVER))
    assert second.jobs["test"].status == "queued"
    fleet.cancel(first.id)
    assert b.pending[ARM][2].is_set()
    assert first.jobs["test"].status == "cancelling"
    assert fleet.resources()[1] == {"north": ARM} and b.calls.empty()
    await b.complete(ARM)
    assert first.status == "cancelled"
    assert await b.started() == (ROVER, "north")
    await b.complete(ROVER)


async def test_same_robot_cannot_run_twice_even_in_different_zones(fleet):
    fleet.dispatch(single(ROVER, "south"))
    run = fleet.dispatch(single(ROVER))
    assert run.jobs["test"].status == "queued"
    fleet.cancel(run.id)
    assert run.status == "cancelled"
    await fleet.backend.started()
    await fleet.backend.complete(ROVER)
    assert fleet.backend.calls.empty()


async def test_progress_is_not_a_replan_event(fleet):
    cursor = fleet.cursor
    run = fleet.dispatch(single())
    await fleet.backend.started()
    feedback = fleet.backend.pending[ARM][1]
    feedback(0.5, "grasp")
    feedback(0.2, "delayed feedback")
    assert run.jobs["test"].progress == 0.5
    assert not (await fleet.wait_for_event(cursor, 0.01))["events"]
    fleet.change("moved object")
    event = await fleet.wait_for_event(cursor, 0.1)
    assert [e["message"] for e in event["events"]] == ["moved object"]
    waiter = asyncio.create_task(fleet.wait_for_event(event["cursor"], 0.4))
    await fleet.backend.complete(ARM)
    assert (await waiter)["events"][0]["kind"] == "task"


async def test_lost_ack_latches_zone_and_isolates_conflicting_queue(fleet):
    run = fleet.dispatch(single())
    await fleet.backend.started()
    other = fleet.dispatch(single(ROVER))
    fleet.backend.pending[ARM][0].set_exception(StopUnconfirmed("server disappeared"))
    await asyncio.sleep(0)
    assert run.status == other.status == "failed"
    assert fleet.resources()[1] == {"north": ARM}
    with pytest.raises(ValueError, match="quarantined"):
        fleet.dispatch(single(ROVER))
    fleet.dispatch(single(ROVER, "south"))
    assert await fleet.backend.started() == (ROVER, "south")
    await fleet.backend.complete(ROVER)


async def test_ignored_cancellation_hits_watchdog(fleet):
    run = fleet.dispatch(single(timeout_s=0.03))
    await fleet.backend.started()
    await asyncio.wait_for(fleet.backend.pending[ARM][2].wait(), timeout=1)
    assert run.jobs["test"].status == "cancelling"
    async with asyncio.timeout(1):
        while not fleet.quarantine:
            await fleet.wait_for_update(fleet.revision)
    assert run.jobs["test"].status == "timed_out"
    assert fleet.resources()[1]["north"] == ARM


async def test_heartbeat_loss_stops_and_reconnect_does_not_restart(fleet):
    run = fleet.dispatch(single())
    await fleet.backend.started()
    fleet.robots[ARM].last_seen -= 10
    await asyncio.wait_for(fleet.backend.pending[ARM][2].wait(), timeout=1)
    with pytest.raises(ValueError, match="unavailable"):
        fleet.dispatch(single())
    await fleet.backend.complete(ARM, False)
    fleet.register(MANIFESTS[ARM])
    assert run.status == "failed" and fleet.backend.calls.empty()
    assert fleet.robots[ARM].online


async def test_an_offline_robot_keeps_its_zones_until_a_person_releases_them(fleet):
    fleet.observe(ARM, occupied_zones=["north"])
    with pytest.raises(ValueError, match="not an offline robot"):
        fleet.release_zones(ARM)
    fleet.robots[ARM].last_seen -= 10
    async with asyncio.timeout(1):
        while fleet.robots[ARM].online:
            await fleet.wait_for_update(fleet.revision)
    assert fleet.resources()[1] == {"north": ARM}
    run = fleet.dispatch(single(ROVER))
    assert run.jobs["test"].message == f"Waiting for {ARM} (offline) to clear north"
    app = httpx.ASGITransport(create_app(fleet))
    async with httpx.AsyncClient(transport=app, base_url="http://127.0.0.1") as console:
        path = f"/api/robots/{ARM}/zones/release"
        assert (await console.post(path)).status_code == 200
        assert (await console.post(path)).status_code == 409
    assert await fleet.backend.started() == (ROVER, "north")
    await fleet.backend.complete(ROVER)


async def test_a_quarantine_covers_the_zone_that_the_robot_was_leaving(fleet):
    fleet.observe(ROVER, occupied_zones=["south"])
    fleet.dispatch(single(ROVER))
    await fleet.backend.started()
    fleet.backend.pending[ROVER][0].set_exception(StopUnconfirmed("lost"))
    await asyncio.sleep(0)
    assert fleet.quarantine == {ROVER: ("north", "south")}


async def test_queued_skill_revalidated_on_manifest_change(fleet):
    fleet.dispatch(single())
    await fleet.backend.started()
    queued = fleet.dispatch(single(ROVER))
    fleet.register(MANIFESTS[ROVER].model_copy(update={"skills": []}))
    assert queued.status == "failed"
    await fleet.backend.complete(ARM)
    assert fleet.backend.calls.empty()


async def test_cancel_immediately_never_sends_goal(fleet):
    run = fleet.dispatch(DEMO)
    fleet.cancel(run.id)
    await asyncio.sleep(0)
    assert run.status == "cancelled"
    assert not fleet.resources()[0] and fleet.backend.calls.empty()


async def test_shutdown_wakes_event_waiters_and_stops_admission(fleet):
    waiting = asyncio.create_task(fleet.wait_for_event(fleet.cursor, 30))
    await asyncio.sleep(0)
    fleet.begin_shutdown()
    update = await asyncio.wait_for(waiting, timeout=1)
    assert update["events"][-1]["kind"] == "server"
    with pytest.raises(ValueError, match="shutdown"):
        fleet.dispatch(single())


async def test_shutdown_stops_a_robot_that_an_agent_waits_for(fleet):
    """The server closes only after the open request, which lasts as long as the task."""
    call = {"robot": ARM, "skill": "work", "params": {}, "wait": True}
    waiting = asyncio.create_task(create_mcp(fleet).call_tool("dispatch_skill", call))
    await fleet.backend.started()
    fleet.begin_shutdown()
    assert fleet.backend.pending[ARM][2].is_set()
    await fleet.backend.complete(ARM, success=False)
    result = (await asyncio.wait_for(waiting, timeout=1)).structuredContent
    assert (result["status"], result["message"]) == (
        "cancelled",
        "Cancelled by the server shutting down",
    )


async def test_uncertain_cancel_reports_failure_and_keeps_reservation(fleet):
    run = fleet.dispatch(single())
    await fleet.backend.started()
    fleet.cancel(run.id)
    fleet.backend.pending[ARM][0].set_exception(StopUnconfirmed("no terminal result"))
    await asyncio.sleep(0)
    assert run.status == "failed"
    assert fleet.resources()[1] == {"north": ARM}
    assert "Stop unconfirmed" in run.jobs["test"].message


async def test_mutated_plan_is_revalidated_before_admission(fleet):
    plan = single()
    plan.tasks.append(plan.tasks[0])
    with pytest.raises(ValidationError, match="duplicate task ID"):
        fleet.dispatch(plan)

    plan.tasks.pop()
    plan.tasks[0].timeout_s = 0
    with pytest.raises(ValidationError, match="timeout_s"):
        fleet.dispatch(plan)

    assert not fleet.runs and not fleet.resources()[0] and fleet.backend.calls.empty()


async def test_register_takes_a_snapshot_of_mutable_capabilities(fleet):
    manifest = MANIFESTS[ARM].model_copy(deep=True)
    manifest.policy = "Replacement arm policy"
    fleet.register(manifest)
    manifest.skills[0].zones.clear()

    fleet.dispatch(single())
    assert await fleet.backend.started() == (ARM, None)
    assert fleet.resources()[1] == {"north": ARM}
    await fleet.backend.complete(ARM)


async def test_expired_task_never_sends_goal(fleet, monkeypatch):
    now = scheduler.monotonic()
    monkeypatch.setattr(scheduler, "monotonic", lambda: now)
    run = fleet.dispatch(single(timeout_s=0.1))
    now += 0.2
    await asyncio.wait_for(run.jobs["test"].worker, timeout=1)

    assert run.jobs["test"].status == "timed_out"
    assert not fleet.resources()[0] and fleet.backend.calls.empty()


async def test_backend_coroutine_cancellation_immediately_quarantines_resources(fleet):
    run = fleet.dispatch(single())
    await fleet.backend.started()
    other = fleet.dispatch(single(ROVER))
    fleet.backend.pending[ARM][0].cancel()
    await asyncio.sleep(0)

    assert run.status == other.status == "failed"
    assert fleet.resources()[1] == {"north": ARM}


async def test_late_driver_error_cannot_replace_watchdog_outcome(fleet, monkeypatch):
    execute = fleet.backend.execute

    async def late_error(*args):
        try:
            return await execute(*args)
        except asyncio.CancelledError as exc:
            raise StopUnconfirmed("Late driver error") from exc

    monkeypatch.setattr(fleet.backend, "execute", late_error)
    run = fleet.dispatch(single())
    await fleet.backend.started()
    fleet.cancel(run.id)
    await asyncio.wait_for(run.jobs["test"].worker, timeout=1)

    assert run.status == "failed"
    assert "Cancellation deadline exceeded" in run.jobs["test"].message
    assert sum(event["kind"] == "safety" for event in fleet.events) == 1


async def test_world_keeps_recent_finishes_in_completion_order(fleet):
    older = fleet.dispatch(single())
    await fleet.backend.started()
    completed = []
    for _ in range(4):
        run = fleet.dispatch(single(ROVER, "south"))
        await fleet.backend.started()
        await fleet.backend.complete(ROVER)
        completed.append(run.id)

    active = fleet.dispatch(single(ROVER, "south"))
    await fleet.backend.started()
    await fleet.backend.complete(ARM)

    ids = [run["id"] for run in fleet.world()["runs"]]
    assert ids == [active.id, *completed[-2:], older.id]
    # An event wait leaves out what the agent already saw finish.
    assert [run["id"] for run in fleet.update(since=fleet.cursor)["runs"]] == [active.id]
    await fleet.backend.complete(ROVER)


async def test_an_update_shortens_only_the_steps_already_seen_to_succeed(fleet):
    fleet.dispatch(DEMO)
    await fleet.backend.started()
    await fleet.backend.started()

    def tasks(since):
        return fleet.update(since=since)["runs"][0]["tasks"]

    before = fleet.cursor
    await fleet.backend.complete(ARM)
    # A client that lost the reply asks again from the old cursor and still gets it all.
    assert tasks(before)["north_work"] == {"robot": ARM, "status": "succeeded", "message": "done"}
    assert tasks(fleet.cursor)["north_work"] == {"status": "succeeded"}
    assert fleet.world()["runs"][0]["tasks"]["north_work"]["message"] == "done"
    await fleet.backend.complete(ROVER)
    await fleet.backend.started()
    fleet.backend.pending[ROVER][1](0.4, "Halfway")
    assert tasks(fleet.cursor)["north_patrol"]["message"] == "Halfway"
    await fleet.backend.complete(ROVER)


async def test_an_update_keeps_the_reason_for_a_failure(fleet):
    chain = Plan(
        goal="chain",
        tasks=[
            Task(id="first", robot=ARM, skill="work"),
            Task(id="long", robot=ROVER, skill="patrol", params={"zone": "south"}),
        ],
    )
    fleet.dispatch(chain)
    await fleet.backend.started()
    await fleet.backend.started()
    await fleet.backend.complete(ARM, success=False)
    task = fleet.update(since=fleet.cursor)["runs"][0]["tasks"]["first"]
    assert task == {"robot": ARM, "status": "failed", "message": "done"}
    await fleet.backend.complete(ROVER)


async def test_an_update_lists_entity_values_that_have_ever_changed(fleet):
    def valves(**positions):
        fleet.set_entities(
            Entity(id=k, kind="valve", label=k, attributes={"position": v, "reach_from": ["north"]})
            for k, v in positions.items()
        )

    def changes():
        return fleet.update(since=fleet.cursor)["entities"]

    valves(V1="open", V2="open")
    assert changes() == []
    valves(V1="closed", V2="open")
    assert changes() == [{"id": "V1", "attributes": {"position": "closed"}}]
    # Back at its first value it is still listed, or the agent would believe it closed.
    valves(V1="open", V2="open")
    assert changes() == [{"id": "V1", "attributes": {"position": "open"}}]
    valves(V1="open", V3="open")
    first, second, third = changes()
    assert first["id"] == "V1" and second == {"id": "V2", "removed": True}
    assert third["label"] == "V3" and third["attributes"]["reach_from"] == ["north"]


async def test_entities_that_appear_after_the_agent_looked_are_announced(fleet):
    valve = Entity(id="V1", kind="valve", label="V1", attributes={"position": "open"})
    fleet.set_entities([valve], namespace="early")
    cursor = fleet.cursor  # Nobody has looked yet, so there is nothing to announce.
    assert not (await fleet.wait_for_event(cursor, 0.01))["events"]
    await create_mcp(fleet).call_tool("get_world_state", {})
    fleet.set_entities([], namespace="late")
    fleet.set_entities([valve.model_copy(update={"id": "V2"})], namespace="late")
    (event,) = (await fleet.wait_for_event(cursor, 1))["events"]
    assert event["message"] == "New entities, call get_world_state · V2"


async def test_a_cancelled_task_says_who_cancelled_it(fleet):
    fleet.dispatch(single())
    await fleet.backend.started()  # The arm holds the zone, so each rover task stays queued.
    app = httpx.ASGITransport(create_app(fleet))
    async with httpx.AsyncClient(transport=app, base_url="http://127.0.0.1") as console:
        by_agent, by_person = fleet.dispatch(single(ROVER)), fleet.dispatch(single(ROVER))
        await create_mcp(fleet).call_tool("cancel", {"run_id": by_agent.id})
        assert (await console.post(f"/api/runs/{by_person.id}/cancel")).status_code == 200
    assert by_agent.jobs["test"].message == "Cancelled by the agent"
    assert by_person.jobs["test"].message == "Cancelled by a person at the console"
    assert fleet.events[-1]["message"].endswith("Cancelled by a person at the console")
    await fleet.backend.complete(ARM)


async def test_baseline_and_clear_history_reset_entity_changes(fleet):
    valve_a = Entity(id="VA", kind="valve", label="VA", attributes={"position": "open"})
    valve_b = Entity(id="VB", kind="valve", label="VB", attributes={"position": "open"})
    fleet.set_entities([valve_a], namespace="a")
    fleet.set_entities([valve_b], namespace="b")
    await create_mcp(fleet).call_tool("get_world_state", {})

    fleet.set_entities(
        [valve_a.model_copy(update={"attributes": {"position": "closed"}})], namespace="a"
    )
    fleet.set_entities(
        [valve_b.model_copy(update={"attributes": {"position": "closed"}})], namespace="b"
    )
    assert {item["id"] for item in fleet.entity_changes()} == {"VA", "VB"}

    cursor = fleet.cursor
    fleet.set_entities([valve_a], namespace="a", baseline=True)
    # Only namespace a's diff is cleared, and no late-entity announcement fires.
    assert [item["id"] for item in fleet.entity_changes()] == ["VB"]
    assert fleet.entities["VA"].attributes["position"] == "open"
    assert not (await fleet.wait_for_event(cursor, 0.01))["events"]

    fleet.clear_history()
    assert fleet.entity_changes() == []
    assert fleet._entities_read is False
