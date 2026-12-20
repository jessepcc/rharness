import asyncio

import pytest
from apartment_plan import DEMO
from mcp.server.fastmcp.exceptions import ToolError
from pydantic import ValidationError

from rharness import fleet as scheduler
from rharness.contracts import Plan, Result, Skill, StopUnconfirmed, Task, TaskRef
from rharness.fleet import Fleet
from rharness.mcp_server import create_mcp
from rharness.sim import ARM, MANIFESTS, VACUUM


class Controlled:
    """Resolve robot futures explicitly so the tests never depend on a racing motion."""

    def __init__(self):
        self.calls = asyncio.Queue()
        self.pending = {}

    async def start(self, fleet):
        self.fleet = fleet
        for manifest in MANIFESTS.values():
            fleet.register(manifest)

    async def close(self):
        pass

    async def execute(self, robot, skill, params, timeout_s, feedback, cancel):
        assert robot not in self.pending
        finished = asyncio.get_running_loop().create_future()
        self.pending[robot] = (finished, feedback, cancel)
        self.calls.put_nowait((robot, params.get("room")))
        try:
            return await finished
        finally:
            del self.pending[robot]

    async def started(self):
        return await asyncio.wait_for(self.calls.get(), timeout=1)

    async def complete(self, robot, success=True):
        self.pending[robot][0].set_result(Result(success=success, summary="done"))
        await asyncio.sleep(0)


@pytest.fixture
async def fleet():
    f = Fleet(Controlled(), grace_s=0.1)
    await f.start()
    yield f
    await f.close()


def single(robot=ARM, room="desk", **kwargs):
    spec = Task(
        id="test",
        robot=robot,
        skill="sort_blocks" if robot == ARM else "vacuum_room",
        params={} if robot == ARM else {"room": room},
        **kwargs,
    )
    return Plan(goal="test", tasks=[spec])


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
                Task(id=id, robot=ARM, skill="sort_blocks", depends_on=parents)
                for id, parents in deps
            ],
        )


@pytest.mark.parametrize(
    "patch",
    [
        {"robot": "absent"},
        {"skill": "fly"},
        {"params": {"room": "garage"}},
        {"params": {"room": "desk", "zones": []}},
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
            Task(id="a", robot=ARM, skill="sort_blocks", **fields)
    with pytest.raises(ValidationError):
        Skill(
            name="x",
            description="x",
            params_schema={"$ref": "https://example.com/schema"},
            zones=[],
        )


async def test_demo_parallelism_handoff_and_snapshots(fleet):
    b = fleet.backend
    run = fleet.dispatch(DEMO)
    assert {await b.started(), await b.started()} == {(ARM, None), (VACUUM, "living_room")}
    assert fleet.resources()[1] == {"desk": ARM, "living_room": VACUUM}
    fleet.frame(ARM, "camera_3p", b"before")
    await b.complete(VACUUM)
    assert b.calls.empty()
    await b.complete(ARM)
    assert await b.started() == (VACUUM, "desk")
    fleet.frame(ARM, "camera_3p", b"after")
    assert run.jobs["desk_cleared"].image == b"before"
    assert fleet.resources()[1] == {"desk": VACUUM}
    await b.complete(VACUUM)
    assert run.status == "succeeded" and fleet.resources() == (set(), {})


async def test_failure_blocks_only_descendants(fleet):
    run = fleet.dispatch(DEMO)
    await fleet.backend.started()
    await fleet.backend.started()
    await fleet.backend.complete(ARM, False)
    assert run.jobs["desk_floor_clean"].status == "blocked"
    assert run.jobs["living_room_clean"].status == "running"
    await fleet.backend.complete(VACUUM)
    assert run.status == "failed" and fleet.backend.calls.empty()


async def test_run_blocked_by_a_failed_cross_run_prerequisite_reports_failed(fleet):
    first = fleet.dispatch(single(ARM))
    await fleet.backend.started()
    later = Task(
        id="later",
        robot=VACUUM,
        skill="vacuum_room",
        params={"room": "living_room"},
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
            Task(id="sort", robot=ARM, skill="sort_blocks"),
            Task(
                id="clean",
                robot=VACUUM,
                skill="vacuum_room",
                params={"room": "desk"},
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

    other = single(VACUUM, room="living_room").model_dump()
    stale = await call("validate_plan", plan=other, expected_revision=revision)
    assert not stale["valid"] and "Stale revision" in stale["error"]
    with pytest.raises(ToolError, match="Stale revision"):
        await call("dispatch_plan", plan=other, expected_revision=revision)
    fleet.observe(VACUUM, occupied_zones=["living_room"])
    assert (await call("get_world_state"))["revision"] > running

    await fleet.backend.complete(ARM)
    assert fleet.runs[accepted["run_id"]].status == "succeeded"


async def test_cross_run_zone_gate_and_cancel_handshake(fleet):
    b = fleet.backend
    first = fleet.dispatch(single())
    await b.started()
    second = fleet.dispatch(single(VACUUM))
    assert second.jobs["test"].status == "queued"
    fleet.cancel(first.id)
    assert b.pending[ARM][2].is_set()
    assert first.jobs["test"].status == "cancelling"
    assert fleet.resources()[1] == {"desk": ARM} and b.calls.empty()
    await b.complete(ARM)
    assert first.status == "cancelled"
    assert await b.started() == (VACUUM, "desk")
    await b.complete(VACUUM)


async def test_same_robot_cannot_run_twice_even_in_different_zones(fleet):
    fleet.dispatch(single(VACUUM, "living_room"))
    run = fleet.dispatch(single(VACUUM))
    assert run.jobs["test"].status == "queued"
    fleet.cancel(run.id)
    assert run.status == "cancelled"
    await fleet.backend.started()
    await fleet.backend.complete(VACUUM)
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
    other = fleet.dispatch(single(VACUUM))
    fleet.backend.pending[ARM][0].set_exception(StopUnconfirmed("server disappeared"))
    await asyncio.sleep(0)
    assert run.status == other.status == "failed"
    assert fleet.resources()[1] == {"desk": ARM}
    with pytest.raises(ValueError, match="quarantined"):
        fleet.dispatch(single(VACUUM))
    fleet.dispatch(single(VACUUM, "living_room"))
    assert await fleet.backend.started() == (VACUUM, "living_room")
    await fleet.backend.complete(VACUUM)


async def test_ignored_cancellation_hits_watchdog(fleet):
    run = fleet.dispatch(single(timeout_s=0.03))
    await fleet.backend.started()
    await asyncio.wait_for(fleet.backend.pending[ARM][2].wait(), timeout=1)
    assert run.jobs["test"].status == "cancelling"
    async with asyncio.timeout(1):
        while not fleet.quarantine:
            await fleet.wait_for_update(fleet.revision)
    assert run.jobs["test"].status == "timed_out"
    assert fleet.resources()[1]["desk"] == ARM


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


async def test_queued_skill_revalidated_on_manifest_change(fleet):
    fleet.dispatch(single())
    await fleet.backend.started()
    queued = fleet.dispatch(single(VACUUM))
    fleet.register(MANIFESTS[VACUUM].model_copy(update={"skills": []}))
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


async def test_uncertain_cancel_reports_failure_and_keeps_reservation(fleet):
    run = fleet.dispatch(single())
    await fleet.backend.started()
    fleet.cancel(run.id)
    fleet.backend.pending[ARM][0].set_exception(StopUnconfirmed("no terminal result"))
    await asyncio.sleep(0)
    assert run.status == "failed"
    assert fleet.resources()[1] == {"desk": ARM}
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
    assert fleet.resources()[1] == {"desk": ARM}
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
    other = fleet.dispatch(single(VACUUM))
    fleet.backend.pending[ARM][0].cancel()
    await asyncio.sleep(0)

    assert run.status == other.status == "failed"
    assert fleet.resources()[1] == {"desk": ARM}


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


async def test_summary_keeps_recent_finishes_in_completion_order(fleet):
    older = fleet.dispatch(single())
    await fleet.backend.started()
    completed = []
    for _ in range(4):
        run = fleet.dispatch(single(VACUUM, "living_room"))
        await fleet.backend.started()
        await fleet.backend.complete(VACUUM)
        completed.append(run.id)

    active = fleet.dispatch(single(VACUUM, "living_room"))
    await fleet.backend.started()
    await fleet.backend.complete(ARM)

    ids = [run["id"] for run in fleet.summary()["runs"]]
    assert ids == [active.id, *completed[-2:], older.id]
    await fleet.backend.complete(VACUUM)
