"""The admission predicate, checked on every input, and the order in which it is applied."""

from itertools import product

from fakes import ARM, ROVER

from rharness.contracts import Plan, Task, TaskRef
from rharness.fleet import can_admit_job


def test_can_admit_job_on_every_combination():
    """Two robots, one zone and all 512 combinations of the inputs."""
    admitted = rejected = 0
    for (
        deps,
        online,
        auto,
        busy_a,
        q_a,
        q_z,
        holder_a,
        holder_b,
        blk,
    ) in product((False, True), repeat=9):
        holders: dict[str, set[str]] = {"north": set()}
        if holder_a:
            holders["north"].add("arm_1")
        if holder_b:
            holders["north"].add("rover_1")
        ok = can_admit_job(
            robot="arm_1",
            zones=("north",),
            deps_succeeded=deps,
            online=online,
            autonomous=auto,
            busy_robots={"arm_1"} if busy_a else set(),
            quarantined_robots={"arm_1"} if q_a else set(),
            quarantined_zones={"north"} if q_z else set(),
            zone_holders=holders,
            denied_zones={"north"} if blk else set(),
        )
        expected = (
            deps
            and online
            and auto
            and not busy_a
            and not q_a
            and not q_z
            and not holder_b
            and not blk
        )
        assert ok is expected
        if ok:
            admitted += 1
        else:
            rejected += 1
    assert admitted == 2 and rejected == 510


async def test_priority_ordering_and_cross_run_dependencies(fleet):
    backend = fleet.backend
    # Hold the north zone with the arm so two rover jobs queue behind it.
    hold = fleet.dispatch(Plan(goal="hold", tasks=[Task(id="h", robot=ARM, skill="work")]))
    low = fleet.dispatch(
        Plan(
            goal="low",
            tasks=[
                Task(
                    id="lo",
                    robot=ROVER,
                    skill="patrol",
                    params={"zone": "north"},
                    priority=1,
                )
            ],
        )
    )
    high = fleet.dispatch(
        Plan(
            goal="high",
            tasks=[
                Task(
                    id="hi",
                    robot=ROVER,
                    skill="patrol",
                    params={"zone": "north"},
                    priority=10,
                )
            ],
        )
    )
    assert low.jobs["lo"].status == "queued" and high.jobs["hi"].status == "queued"
    await backend.complete(ARM)
    assert high.jobs["hi"].status == "running"
    assert low.jobs["lo"].status == "queued"
    await backend.complete(ROVER)
    assert low.jobs["lo"].status == "running"
    await backend.complete(ROVER)
    assert hold.status == high.status == low.status == "succeeded"

    # Cross-run dependency succeeds when prerequisite succeeds.
    r1 = fleet.dispatch(Plan(goal="r1", tasks=[Task(id="a", robot=ARM, skill="work")]))
    r2 = fleet.dispatch(
        Plan(
            goal="r2",
            tasks=[
                Task(
                    id="b",
                    robot=ROVER,
                    skill="patrol",
                    params={"zone": "south"},
                    after_tasks=[TaskRef(run_id=r1.id, task_id="a")],
                )
            ],
        )
    )
    assert r2.jobs["b"].status == "queued"
    await backend.complete(ARM)
    assert r2.jobs["b"].status == "running"
    await backend.complete(ROVER)
    assert r2.status == "succeeded"

    # Cross-run dependency blocks when prerequisite fails, and rejects already-failed ref.
    r3 = fleet.dispatch(Plan(goal="r3", tasks=[Task(id="a", robot=ARM, skill="work")]))
    r4 = fleet.dispatch(
        Plan(
            goal="r4",
            tasks=[
                Task(
                    id="b",
                    robot=ROVER,
                    skill="patrol",
                    params={"zone": "south"},
                    after_tasks=[TaskRef(run_id=r3.id, task_id="a")],
                )
            ],
        )
    )
    await backend.complete(ARM, success=False)
    assert r4.jobs["b"].status == "blocked"
    assert (
        fleet.validate(
            Plan(
                goal="bad",
                tasks=[
                    Task(
                        id="c",
                        robot=ROVER,
                        skill="patrol",
                        params={"zone": "south"},
                        after_tasks=[TaskRef(run_id=r3.id, task_id="a")],
                    )
                ],
            )
        )["valid"]
        is False
    )
