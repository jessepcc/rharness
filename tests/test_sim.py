"""The simulated robots under the real harness: contact physics, interlocks and stopping."""

import asyncio
import os
import sys

import pytest
from fakes import settled

if sys.platform == "darwin":
    os.environ.setdefault("MUJOCO_GL", "cgl")

from rharness.contracts import Check, Plan, Task
from rharness.fleet import Fleet
from rharness.sim.backend import SimBackend, parse_roster
from rharness.sim.robots import valve_access

SEED = 5


@pytest.fixture
async def sim():
    backend = SimBackend(seed=SEED, speed=20)
    fleet = Fleet(backend, grace_s=4)
    await fleet.start()
    yield fleet, backend
    await fleet.close()


def task(id, robot, skill, *, expect=(), depends_on=(), **params):
    return Task(
        id=id,
        robot=robot,
        skill=skill,
        params=params,
        timeout_s=60,
        expect=list(expect),
        depends_on=list(depends_on),
    )


async def test_the_operator_turns_a_real_lever_and_the_harness_measures_it(sim):
    fleet, backend = sim
    incident = backend._scene.incident
    valve = incident.open_point
    bay = fleet.entities[f"V{valve}"].attributes["reach_from"][0]
    plan = Plan(
        goal="Open the open point",
        tasks=[
            task("test_gas", "scout_1", "inspect_bay", bay=bay),
            task(
                "open",
                "operator_1",
                "operate_valve",
                valve=f"V{valve}",
                position="open",
                bay=bay,
                depends_on=["test_gas"],
                expect=[Check(entity=f"V{valve}", attribute="position", op="==", value="open")],
            ),
        ],
    )
    before = backend._scene.plant.opening[valve - 1]
    run = await settled(fleet, fleet.dispatch(plan), timeout_s=60)
    if fleet.denied("operator_1").get(bay):
        pytest.skip("this bay is gassed in the chosen incident")
    assert run.status == "succeeded", run.brief()
    assert before == 0 and backend._scene.plant.opening[valve - 1] > 0.9
    # The scout's evidence is numbers and a photo, not only prose.
    found = run.jobs["test_gas"]
    assert found.data["profile"] and found.image.startswith(b"\xff\xd8")


async def test_an_unrated_robot_waits_outside_a_gassed_bay(sim):
    fleet, backend = sim
    leak = f"bay_{backend._scene.incident.leak_section}"
    scan = fleet.dispatch(
        Plan(goal="Scan", tasks=[task("scan", "scout_1", "inspect_bay", bay=leak)])
    )
    await settled(fleet, scan, timeout_s=60)
    assert leak in fleet.denied("operator_1") and leak not in fleet.denied("scout_1")
    valve = next(v for v in fleet.entities.values() if leak in v.attributes.get("reach_from", ()))
    run = fleet.dispatch(
        Plan(
            goal="Enter",
            tasks=[
                task(
                    "enter",
                    "operator_1",
                    "operate_valve",
                    valve=valve.id,
                    position="closed",
                    bay=leak,
                )
            ],
        )
    )
    await asyncio.sleep(0.5)
    assert run.jobs["enter"].status == "queued" and leak in run.jobs["enter"].message
    assert backend._scene.exposure_s == 0
    fleet.cancel(run.id)


async def test_cancelling_a_moving_robot_ends_with_it_standing_still(sim):
    fleet, backend = sim
    run = fleet.dispatch(Plan(goal="Go", tasks=[task("go", "scout_1", "inspect_bay", bay="bay_3")]))
    async with asyncio.timeout(20):
        while backend._scene.robots["scout_1"].speed < 0.3:  # noqa: ASYNC110 - physics has no event
            await asyncio.sleep(0.01)
    fleet.cancel(run.id)
    await settled(fleet, run, timeout_s=10)
    assert run.status == "cancelled" and not fleet.quarantine
    assert backend._scene.robots["scout_1"].speed < 0.05


async def test_a_robot_standing_in_the_way_is_reported_and_can_be_moved(sim):
    fleet, backend = sim
    # Every bay is shut to an unrated robot until its detector has reported.
    async with asyncio.timeout(10):
        while len(shut := fleet.denied("operator_1")) > 3:
            await fleet.wait_for_update(fleet.revision)
    valve, bay, x = next(
        (f"V{v}", bay, x)
        for v in range(1, 8)
        for bay, x in valve_access(v).items()
        if bay.startswith("bay") and bay not in shut
    )
    scout = backend._scene.robots["scout_2"]
    side = 1 if int(bay[-1]) <= 3 else -1
    await backend._run(scout.xyz.__setitem__, slice(0, 2), (x, side * 1.7))
    blocked = Plan(
        goal="Reach the valve",
        tasks=[task("go", "operator_1", "operate_valve", valve=valve, position="open", bay=bay)],
    )
    cursor, run = fleet.cursor, fleet.dispatch(blocked)
    async with asyncio.timeout(20):
        while not any("held up" in e["message"] for e in fleet.events):
            update = await fleet.wait_for_event(cursor, 15)
            cursor = update["cursor"]
    assert run.jobs["go"].message.startswith("Waiting for scout_2 to move")
    fleet.dispatch(Plan(goal="Clear", tasks=[task("home", "scout_2", "return_home")]))
    await settled(fleet, run, timeout_s=30)
    assert run.status == "succeeded", run.brief()


async def test_a_plan_with_an_unreachable_valve_is_rejected_before_motion(sim):
    fleet, _ = sim
    plan = Plan(
        goal="Reach too far",
        tasks=[task("x", "operator_1", "operate_valve", valve="V1", position="open", bay="bay_4")],
    )
    with pytest.raises(ValueError, match="V1 is reached from"):
        fleet.dispatch(plan)
    assert not fleet.runs


async def test_a_new_incident_waits_for_the_running_plan(sim):
    fleet, backend = sim
    run = fleet.dispatch(Plan(goal="Go", tasks=[task("go", "scout_1", "inspect_bay", bay="bay_1")]))
    with pytest.raises(ValueError, match="Finish the current mission first"):
        await backend.new_incident(7)
    fleet.cancel(run.id)
    await settled(fleet, run, timeout_s=10)
    await backend._run(backend._scene.observe_valve, 1, "scout_1")
    await asyncio.sleep(0.4)
    assert fleet.entity_changes()
    before = fleet.describe_site()["documents"]
    await backend.new_incident(7)
    assert backend.seed == 7 and not fleet.runs
    assert fleet.describe_site()["documents"] != before
    assert fleet.entity_changes() == []
    assert fleet.update(since=fleet.cursor)["entities"] == []


@pytest.mark.parametrize(
    ("text", "roster"),
    [("scout=1,operator=1", {"scout": 1, "operator": 1}), ("drone", {"drone": 1})],
)
def test_roster_from_the_command_line(text, roster):
    assert parse_roster(text) == roster


@pytest.mark.parametrize("text", ["tank=1", "scout=9", "scout=1,scout=1", "scout=3,operator=2"])
def test_impossible_rosters_are_rejected(text):
    with pytest.raises(ValueError):
        parse_roster(text)
