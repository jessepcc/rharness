"""The published examples must run as written."""

import asyncio
from pathlib import Path

import pytest
from fakes import settled

from examples.custom_robot import CartBackend
from rharness.contracts import Plan, Task
from rharness.fleet import Fleet
from rharness.site import Site

SITE = Path(__file__).parents[1] / "examples" / "site.json"


def drive(place):
    return Plan(
        goal=f"Drive to the {place}",
        tasks=[Task(id="go", robot="cart_1", skill="go_to", params={"place": place})],
    )


@pytest.fixture
async def workshop():
    fleet = Fleet(CartBackend(speed_mps=30), site=Site.model_validate_json(SITE.read_bytes()))
    await fleet.start()
    yield fleet
    await fleet.close()


async def test_the_example_cart_obeys_the_example_interlock(workshop):
    # No temperature reading yet means no evidence that the press is safe.
    run = workshop.dispatch(drive("press"))
    await asyncio.sleep(0.2)
    assert run.jobs["go"].status == "queued"
    workshop.sensors.put("press_temp", 85)
    await asyncio.sleep(0.2)
    assert run.jobs["go"].status == "queued"
    workshop.sensors.put("press_temp", 30)
    await settled(workshop, run)
    assert run.status == "succeeded" and workshop.robots["cart_1"].occupied_zones == {"press"}


async def test_the_example_cart_stops_on_request(workshop):
    workshop.backend.speed = 0.5
    run = workshop.dispatch(drive("store"))
    await asyncio.sleep(0.2)
    workshop.cancel(run.id)
    await settled(workshop, run)
    assert run.status == "cancelled" and not workshop.quarantine
